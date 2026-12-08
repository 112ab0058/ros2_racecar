"""OpenAI-compatible /v1/chat/completions client and Ollama keep_alive=0 unload helper."""

import json
import urllib.error
import urllib.parse
import urllib.request

from openai import OpenAI

from r550_vlm.preprocessing import encode_jpeg_data_url

DEFAULT_API_BASE_URL = 'http://127.0.0.1:11434/v1'
DEFAULT_API_KEY = 'ollama'
DEFAULT_MODEL = 'qwen3-vl:2b-instruct-q8_0'


def build_ollama_generate_url(api_base_url: str) -> str:
    """Derive Ollama /api/generate URL by stripping trailing /v1 from an OpenAI base URL."""
    parts = urllib.parse.urlsplit(api_base_url.strip())
    path = parts.path.rstrip('/')
    if path.endswith('/v1'):
        path = path[:-3]
    generate_path = f'{path}/api/generate'
    return urllib.parse.urlunsplit((parts.scheme, parts.netloc, generate_path, '', ''))


def unload_model(
    api_base_url: str,
    model: str,
    timeout: float = 10.0,
) -> tuple[bool, str]:
    """Send keep_alive=0 to Ollama /api/generate without crashing if offline or non-Ollama."""
    url = build_ollama_generate_url(api_base_url)
    payload = json.dumps({'model': model, 'keep_alive': 0}).encode('utf-8')
    req = urllib.request.Request(
        url,
        data=payload,
        headers={'Content-Type': 'application/json'},
        method='POST',
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            resp.read()
        return True, f'Unloaded model {model} via {url}.'
    except urllib.error.HTTPError as exc:
        return False, f'Ollama unload HTTP {exc.code} at {url}: {exc.reason}'
    except Exception as exc:  # noqa: BLE001
        return False, f'Ollama unload failed at {url}: {exc}'


class OpenAIVLMClient:
    """Thin wrapper around openai.OpenAI(max_retries=0) for vision-language chat completions."""

    def __init__(
        self,
        base_url: str = DEFAULT_API_BASE_URL,
        api_key: str = DEFAULT_API_KEY,
        timeout: float = 30.0,
    ) -> None:
        self._base_url = base_url
        self._api_key = api_key
        self._timeout = timeout
        self._client = self._make_client(base_url, api_key, timeout)

    @staticmethod
    def _make_client(base_url: str, api_key: str, timeout: float) -> OpenAI:
        return OpenAI(
            base_url=base_url,
            api_key=api_key,
            timeout=timeout,
            max_retries=0,
        )

    def reconfigure(self, base_url: str, api_key: str, timeout: float) -> None:
        """Rebuild underlying OpenAI client if endpoint, key, or timeout changed."""
        if (
            base_url != self._base_url
            or api_key != self._api_key
            or timeout != self._timeout
        ):
            self._base_url = base_url
            self._api_key = api_key
            self._timeout = timeout
            self._client = self._make_client(base_url, api_key, timeout)

    def infer_image(
        self,
        *,
        jpeg_bytes: bytes | None = None,
        data_url: str | None = None,
        prompt: str,
        system_prompt: str,
        model: str = DEFAULT_MODEL,
        max_tokens: int = 128,
        timeout: float | None = None,
    ) -> str:
        """Send a single vision-language inference request and return response text."""
        if data_url is None:
            if jpeg_bytes is None:
                raise ValueError('Either jpeg_bytes or data_url must be provided')
            data_url = encode_jpeg_data_url(jpeg_bytes)

        response = self._client.chat.completions.create(
            model=model,
            max_tokens=max_tokens,
            timeout=timeout if timeout is not None else self._timeout,
            messages=[
                {'role': 'system', 'content': system_prompt},
                {
                    'role': 'user',
                    'content': [
                        {'type': 'text', 'text': prompt},
                        {'type': 'image_url', 'image_url': {'url': data_url}},
                    ],
                },
            ],
        )

        if not getattr(response, 'choices', None):
            raise ValueError('OpenAI response contained no choices')
        content = getattr(response.choices[0].message, 'content', None)
        if not isinstance(content, str):
            raise ValueError('OpenAI response choice content is not a string')
        return content


def infer_image(
    *,
    jpeg_bytes: bytes | None = None,
    data_url: str | None = None,
    prompt: str,
    system_prompt: str,
    api_base_url: str = DEFAULT_API_BASE_URL,
    api_key: str = DEFAULT_API_KEY,
    model: str = DEFAULT_MODEL,
    max_tokens: int = 128,
    timeout_sec: float = 30.0,
) -> str:
    """Stateless helper sending a single vision-language chat completion request."""
    client = OpenAIVLMClient(
        base_url=api_base_url,
        api_key=api_key,
        timeout=timeout_sec,
    )
    return client.infer_image(
        jpeg_bytes=jpeg_bytes,
        data_url=data_url,
        prompt=prompt,
        system_prompt=system_prompt,
        model=model,
        max_tokens=max_tokens,
        timeout=timeout_sec,
    )

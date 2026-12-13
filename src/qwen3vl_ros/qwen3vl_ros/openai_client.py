"""OpenAI-compatible /v1/chat/completions client for VLM inference."""

import base64
import json
import urllib.parse
import urllib.request

from openai import OpenAI


def _build_ollama_generate_url(base_url: str) -> str:
    """Derive Ollama /api/generate URL by stripping trailing /v1 from an OpenAI base URL."""
    parts = urllib.parse.urlsplit(base_url.strip())
    path = parts.path.rstrip('/')
    if path.endswith('/v1'):
        path = path[:-3]
    generate_path = f'{path}/api/generate'
    return urllib.parse.urlunsplit((parts.scheme, parts.netloc, generate_path, '', ''))


def _needs_thinking_disabled(model: str) -> bool:
    """Thinking-by-default Qwen3.5 models spend the whole token budget reasoning.

    With the default ``max_tokens=128`` their ``content`` comes back empty and
    only ``reasoning`` is populated, so those models must be asked not to think.
    """
    return model.strip().lower().startswith('qwen3.5')


class OpenAIVLMClient:
    """Thin wrapper around openai.OpenAI for vision-language chat completions."""

    def __init__(
        self,
        base_url: str,
        api_key: str = 'ollama',
        timeout: float = 180.0,
    ) -> None:
        self._base_url = base_url
        self._api_key = api_key
        self._timeout = timeout
        self._client = OpenAI(
            base_url=base_url,
            api_key=api_key,
            timeout=timeout,
            max_retries=0,
        )

    def reconfigure(self, base_url: str, api_key: str, timeout: float) -> None:
        """Rebuild underlying OpenAI client if endpoint or timeout changed."""
        if (
            base_url != self._base_url
            or api_key != self._api_key
            or timeout != self._timeout
        ):
            self._base_url = base_url
            self._api_key = api_key
            self._timeout = timeout
            self._client = OpenAI(
                base_url=base_url,
                api_key=api_key,
                timeout=timeout,
                max_retries=0,
            )

    def infer(
        self,
        *,
        jpeg_bytes: bytes,
        prompt: str,
        system_prompt: str,
        model: str,
        max_tokens: int,
        timeout: float | None = None,
    ) -> str:
        """Send a single vision-language inference request and return response text."""
        encoded = base64.b64encode(jpeg_bytes).decode('ascii')
        data_url = f'data:image/jpeg;base64,{encoded}'

        extra_body = {'reasoning_effort': 'none'} if _needs_thinking_disabled(model) else None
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
            extra_body=extra_body,
        )

        if not getattr(response, 'choices', None):
            raise ValueError('OpenAI response contained no choices')
        message = response.choices[0].message
        content = getattr(message, 'content', None)
        if not isinstance(content, str):
            raise ValueError('OpenAI response choice content is not a string')
        if not content:
            reasoning = getattr(message, 'reasoning', None) or getattr(message, 'thinking', None)
            raise ValueError(
                'Model returned empty content (reasoning consumed the token budget); '
                'disable thinking for this model'
                if reasoning else 'Model returned empty content'
            )
        return content

    def unload_model(
        self,
        *,
        base_url: str,
        model: str,
        timeout: float = 10.0,
    ) -> None:
        """Send keep_alive=0 to Ollama /api/generate to unload the model from memory."""
        url = _build_ollama_generate_url(base_url)
        payload = json.dumps({'model': model, 'keep_alive': 0}).encode('utf-8')
        req = urllib.request.Request(
            url,
            data=payload,
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            resp.read()

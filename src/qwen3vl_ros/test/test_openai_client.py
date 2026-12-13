"""Direct OpenAIVLMClient tests against the fake OpenAI-compatible server."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.dirname(__file__))

from qwen3vl_ros.openai_client import OpenAIVLMClient

from test_support import FakeOpenAIServer


class TestOpenAIVLMClientThinking(unittest.TestCase):

    def setUp(self):
        self.server = FakeOpenAIServer()
        self.port = self.server.start()
        self.client = OpenAIVLMClient(
            base_url=f'http://127.0.0.1:{self.port}/v1', api_key='ollama', timeout=10.0)

    def tearDown(self):
        self.server.stop()

    def _infer(self, model: str) -> str:
        return self.client.infer(
            jpeg_bytes=b'\xff\xd8\xff\xe0fake-jpeg',
            prompt='Describe.', system_prompt='Always respond in English.',
            model=model, max_tokens=128)

    def test_qwen35_disables_thinking(self):
        self.assertEqual(self._infer('qwen3.5:0.8b'), 'Test scene.')
        self.assertEqual(len(self.server.requests), 1)
        self.assertEqual(self.server.requests[0].get('reasoning_effort'), 'none')

    def test_qwen3vl_does_not_disable_thinking(self):
        self.assertEqual(self._infer('qwen3-vl:2b-instruct-q8_0'), 'Test scene.')
        self.assertNotIn('reasoning_effort', self.server.requests[0])

    def test_empty_content_raises(self):
        self.server.reset(response_text='')
        with self.assertRaises(ValueError):
            self._infer('qwen3-vl:2b-instruct-q8_0')


if __name__ == '__main__':
    unittest.main()

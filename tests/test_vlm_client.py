"""OpenAIVlm against a local stand-in for the OpenAI chat-completions endpoint: retries, reasoning
effort, refusals, and the .env file the robot reads its key from."""

import json
import tempfile
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from PIL import Image

from ultron.protocol.frames import Frame
from ultron.protocol.vlm import OpenAIVlm, VlmError, load_env

SCHEMA = {
    "type": "object",
    "properties": {"kind": {"type": "string"}},
    "required": ["kind"],
    "additionalProperties": False,
}


class FakeOpenAI(BaseHTTPRequestHandler):
    script = []  # per request: (status, body dict, headers dict); the last one repeats
    seen = []  # request bodies

    def do_POST(self):
        body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
        type(self).seen.append(body)
        status, reply, headers = self.script[min(len(self.seen) - 1, len(self.script) - 1)]
        if callable(reply):
            status, reply = reply(body)
        data = json.dumps(reply).encode()
        self.send_response(status)
        for name, value in headers.items():
            self.send_header(name, value)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, *args):
        pass


def answer(content='{"kind": "ladder"}', finish="stop", refusal=None):
    return {"choices": [{"finish_reason": finish, "message": {"content": content, "refusal": refusal}}]}


class OpenAIVlmTest(unittest.TestCase):
    def setUp(self):
        FakeOpenAI.seen = []
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), FakeOpenAI)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.slept = []
        self.picture = Frame(Image.new("RGB", (32, 32), "grey"), name="x")

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def vlm(self, **options):
        # The real host name is what turns on reasoning effort; the stand-in answers on localhost.
        vlm = OpenAIVlm(
            model="big",
            triage_model="small",
            base_url="https://api.openai.com/v1",
            api_key="k",
            sleep=self.slept.append,
            **options,
        )
        vlm.base_url = f"http://127.0.0.1:{self.server.server_port}"
        return vlm

    def test_rate_limits_and_overload_are_waited_out(self):
        FakeOpenAI.script = [
            (429, {"error": "slow down"}, {"Retry-After": "1.5"}),
            (503, {"error": "busy"}, {}),
            (200, answer(), {}),
        ]
        self.assertEqual(self.vlm().ask("p", [self.picture], "t", SCHEMA), {"kind": "ladder"})
        self.assertEqual(self.slept, [1.5, 4.0])

    def test_a_client_error_fails_at_once_and_retries_end(self):
        FakeOpenAI.script = [(400, {"error": "bad image"}, {})]
        with self.assertRaises(VlmError):
            self.vlm().ask("p", [self.picture], "t", SCHEMA)
        self.assertEqual((len(FakeOpenAI.seen), self.slept), (1, []))
        FakeOpenAI.seen, FakeOpenAI.script = [], [(500, {"error": "down"}, {})]
        with self.assertRaises(VlmError):
            self.vlm(retries=2).ask("p", [self.picture], "t", SCHEMA)
        self.assertEqual(len(FakeOpenAI.seen), 3)

    def test_quick_checks_and_readings_get_their_own_effort_on_openai_only(self):
        FakeOpenAI.script = [(200, answer(), {})]
        vlm = self.vlm()
        vlm.ask("p", [self.picture], "t", SCHEMA, quick=True)
        vlm.ask("p", [self.picture], "t", SCHEMA, quick=False)
        self.assertEqual(
            [(b["model"], b.get("reasoning_effort")) for b in FakeOpenAI.seen],
            [("small", "minimal"), ("big", "low")],
        )
        local = OpenAIVlm(model="big", base_url=f"http://127.0.0.1:{self.server.server_port}", api_key="")
        local.ask("p", [self.picture], "t", SCHEMA, quick=False)
        self.assertNotIn("reasoning_effort", FakeOpenAI.seen[-1])  # Ollama and friends: nothing extra

    def test_a_model_without_reasoning_effort_is_asked_again_without_it_and_from_then_on(self):
        def strict(body):
            if "reasoning_effort" in body:
                return 400, {"error": {"message": "Unsupported parameter: 'reasoning_effort'"}}
            return 200, answer()

        FakeOpenAI.script = [(200, strict, {})]
        vlm = self.vlm()
        self.assertEqual(vlm.ask("p", [self.picture], "t", SCHEMA, quick=False), {"kind": "ladder"})
        vlm.ask("p", [self.picture], "t", SCHEMA, quick=False)
        self.assertEqual(["reasoning_effort" in b for b in FakeOpenAI.seen], [True, False, False])

    def test_ollama_refusing_thinking_is_asked_again_without_effort(self):
        def ollama(body):
            if "reasoning_effort" in body:
                return 400, {"error": {"message": '"qwen3-vl:8b-instruct" does not support thinking'}}
            return 200, answer()

        FakeOpenAI.script = [(200, ollama, {})]
        vlm = self.vlm()
        self.assertEqual(vlm.ask("p", [self.picture], "t", SCHEMA, quick=False), {"kind": "ladder"})
        self.assertEqual(["reasoning_effort" in b for b in FakeOpenAI.seen], [True, False])

    def test_a_refusal_or_a_cut_off_answer_is_an_error_not_a_crash(self):
        for reply in (
            answer(content=None, refusal="I can't help with that"),
            answer(content="", finish="length"),
        ):
            FakeOpenAI.seen, FakeOpenAI.script = [], [(200, reply, {})]
            with self.assertRaises(VlmError):
                self.vlm().ask("p", [self.picture], "t", SCHEMA)


class EnvFileTest(unittest.TestCase):
    def test_settings_come_from_the_file_without_overriding_the_environment(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / ".env"
            path.write_text(
                '# robot\nexport OpenAI_API="sk-test"\nULTRON_VLM_MODEL=big\nOTHER=x\n'
                "ULTRON_TRIAGE_MODEL='small'\n"
            )
            environ = {"ULTRON_TRIAGE_MODEL": "kept"}
            taken = load_env(path, environ)
        self.assertEqual(sorted(taken), ["OPENAI_API_KEY", "ULTRON_VLM_MODEL"])
        self.assertEqual(
            environ, {"OPENAI_API_KEY": "sk-test", "ULTRON_VLM_MODEL": "big", "ULTRON_TRIAGE_MODEL": "kept"}
        )

    def test_no_file_is_fine(self):
        self.assertEqual(load_env("/nonexistent/.env", {}), [])


if __name__ == "__main__":
    unittest.main()

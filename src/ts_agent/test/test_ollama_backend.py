"""Ollama 백엔드의 단위 시험. 실제 Ollama 없이 돈다: 같은 PC에 가짜 서버를 잠깐 띄워 요청과 답을 본다."""
import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

import pytest

from ts_agent.backend import MockBackend, OllamaBackend, make_backend, plan_schema, read_stats
from ts_agent.plan_format import OPERATIONS, parse_plan
from ts_agent.prompts import SYSTEM, user_prompt
from test_agent import snapshot


class FakeOllama:
    """/api/chat 하나만 아는 가짜 서버. reply(요청 사전) → (상태 코드, 답 사전)."""

    def __init__(self, reply):
        self.requests = []
        fake = self

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                fake.requests.append((self.path, body))
                code, out = reply(body)
                data = json.dumps(out).encode()
                self.send_response(code)
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def log_message(self, *args):
                pass

        self.server = HTTPServer(('127.0.0.1', 0), Handler)
        self.url = f'http://127.0.0.1:{self.server.server_port}'
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture
def fake():
    servers = []

    def start(reply):
        servers.append(FakeOllama(reply))
        return servers[-1]
    yield start
    for s in servers:
        s.close()


def chat(text, **extra):
    return 200, dict(message=dict(role='assistant', content=text), done=True, done_reason='stop', **extra)


def test_request_carries_model_prompts_and_schema(fake):
    server = fake(lambda body: chat('{"no_action": true, "explanation": "없음"}'))
    backend = OllamaBackend(url=server.url, model='qwen3.5:9b', num_ctx=4096)
    backend.complete('지시문', '요청')
    path, body = server.requests[0]
    assert path == '/api/chat'
    assert body['model'] == 'qwen3.5:9b' and body['stream'] is False and body['think'] is False
    assert [m['role'] for m in body['messages']] == ['system', 'user']
    assert body['messages'][0]['content'] == '지시문' and body['messages'][1]['content'] == '요청'
    assert body['options'] == dict(temperature=0.0, num_ctx=4096, num_predict=3000)
    assert list(body['format']['properties'])[-1] == 'no_action'      # 결론은 단계를 다 쓴 뒤에 적게 한다
    assert body['format'] == plan_schema()
    assert backend.model_id == 'ollama:qwen3.5:9b'


@pytest.mark.parametrize('structured, expected', [('json', 'json'), ('none', None)])
def test_structured_modes(fake, structured, expected):
    server = fake(lambda body: chat('{}'))
    OllamaBackend(url=server.url, structured=structured).complete('s', 'u')
    assert server.requests[0][1].get('format') == expected


def test_schema_allows_only_listed_operations():
    step = plan_schema()['properties']['steps']['items']
    assert step['properties']['operation']['enum'] == list(OPERATIONS)
    assert 'SET_WHEEL_SPEED' not in step['properties']['operation']['enum']
    for adapter_field in ('plan_id', 'snapshot_id', 'sender_agent_id'):
        assert adapter_field not in plan_schema()['properties']


def test_a_plan_from_the_server_passes_the_format_check(fake):
    """서버가 계획을 글로 돌려주면 그대로 형식 검사를 통과한다(모의 LLM의 계획을 서버의 답으로 쓴다)."""
    user = user_prompt(snapshot(), 'team_1')
    plan_text = MockBackend().complete(SYSTEM, user)
    server = fake(lambda body: chat(plan_text, prompt_eval_count=900, eval_count=600, total_duration=7_500_000_000,
                                    eval_duration=6_000_000_000))
    backend = OllamaBackend(url=server.url)
    plan, dropped = parse_plan(backend.complete(SYSTEM, user))
    assert plan['team_id'] == 'team_1' and dropped == []
    assert backend.last['output_tokens'] == 600 and backend.last['total_s'] == 7.5 and backend.last['eval_s'] == 6.0


def test_unreachable_server_raises():
    backend = OllamaBackend(url='http://127.0.0.1:9', request_timeout=2.0)
    with pytest.raises(RuntimeError, match='OLLAMA_UNREACHABLE'):
        backend.complete('s', 'u')


def test_http_error_and_empty_answer_raise(fake):
    missing = fake(lambda body: (404, dict(error='model "x" not found')))
    with pytest.raises(RuntimeError, match='OLLAMA_HTTP_404.*not found'):
        OllamaBackend(url=missing.url, model='x').complete('s', 'u')
    empty = fake(lambda body: chat('', ))
    with pytest.raises(RuntimeError, match='OLLAMA_EMPTY'):
        OllamaBackend(url=empty.url).complete('s', 'u')


def test_url_comes_from_the_environment(monkeypatch):
    monkeypatch.setenv('TS_OLLAMA_URL', 'http://10.0.0.1:11434/')
    assert OllamaBackend().url == 'http://10.0.0.1:11434'
    assert OllamaBackend(url='http://a:1').url == 'http://a:1'
    monkeypatch.delenv('TS_OLLAMA_URL')
    assert OllamaBackend().url == 'http://localhost:11434'


def test_make_backend_knows_ollama():
    assert make_backend('ollama', model='m').model_id == 'ollama:m'


def test_read_stats_handles_missing_fields():
    assert read_stats({})['total_s'] == 0 and read_stats({})['output_tokens'] == 0


def test_images_ride_on_the_user_message(fake):
    server = fake(lambda body: chat('{}'))
    backend = OllamaBackend(url=server.url)
    backend.complete('s', 'u', ['QUJD'])
    backend.complete('s', 'u')                                   # 영상이 없으면 images 키도 없다(글만 받는 모델과 같다)
    with_image, without = server.requests[0][1]['messages'], server.requests[1][1]['messages']
    assert with_image[1]['images'] == ['QUJD'] and 'images' not in with_image[0]
    assert 'images' not in without[1]

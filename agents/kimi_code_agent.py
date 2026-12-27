"""Kimi Code for open models on Amazon Bedrock: Harbor's `kimi-code` agent with its own configuration file.

  robodiy run tasks/<name>-standard -m bedrock/global.moonshotai.kimi-k3.1          (AWS_BEARER_TOKEN_BEDROCK in the environment)
  ... -m bedrock/mistral.mistral-large-3-675b-instruct      ... -m bedrock/qwen.qwen3-vl-235b-a22b

Harbor's agent names the model through environment variables, and some things a run needs here cannot be said that way:

1. The reasoning effort. Outside Moonshot's own service the CLI ignores KIMI_MODEL_THINKING_EFFORT, and Bedrock then
   uses its default, `max`. The file names the efforts Kimi K3.1 takes and the one of this run. The two others do not
   reason, and no effort is sent.
2. For Kimi K3.1 the Responses API, so that the model gets its earlier reasoning back in every step (encrypted), as in
   Moonshot's service. The CLI's default for Bedrock is the Chat Completions API, which does not return the reasoning.
3. The context window and the longest answer of each model (MODELS below, from Bedrock's model cards).
4. No web tools. WebSearch and FetchURL are off, for the agent and its subagents, whenever a task restricts the
   network. Harbor does the same for the web tools of Codex and Claude Code.
5. Thirty attempts for a request instead of ten (about a quarter of an hour), because Bedrock limits the tokens per
   minute of an account.
6. Bedrock takes at most three pictures in one request for Mistral Large 3, and the CLI sends every picture of the
   conversation again in each step. For that model picture_limit.py stands between the two and leaves the newest three.
   For Qwen3-VL-235B it takes about ten (`Request exceeds the maximum allowed size`), so the newest ten stay.
7. Now and then a reply of Mistral Large 3 breaks off inside the service: a word or two, then only empty output until the token
   limit. picture_limit.py sends the same request again (up to three times) and drops the broken reply.

Checked with Kimi Code 2.10.2 in Harbor 0.28.0, the pinned versions.
"""
import json
import re
import shlex
from pathlib import Path

from harbor.agents.agent_auth_resolution import ModelConnectionSpec
from harbor.agents.installed.kimi_code import KimiCode as HarborKimiCode
from harbor.models.model_api_format import ModelApiFormat

KEY = "AWS_BEARER_TOKEN_BEDROCK"
REGION = "us-west-2"
SERVICE, PORT = f"https://bedrock-runtime.{REGION}.amazonaws.com", 8437
MODELS = {"moonshotai.kimi-k3.1": {"context": 1_000_000, "efforts": ["low", "high", "max"], "protocol": "openai_responses"},
          "mistral.mistral-large-3-675b-instruct": {"context": 256_000, "output": 32_000, "pictures": 3},
          "qwen.qwen3-vl-235b-a22b": {"context": 256_000, "output": 8_192, "pictures": 10}}


def facts(model):
    m = MODELS.get(re.sub(r"^(global|us|in)\.", "", model))         # without the prefix of an inference profile
    if m is None:
        raise ValueError(f"{model}: agents/kimi_code_agent.py knows {', '.join(MODELS)}")
    return m


def config(model, effort="high", web=False, base_url=None):
    """The CLI's config.toml (a JSON string, number or list is valid TOML)."""
    m = facts(model)
    efforts = m.get("efforts")
    if efforts and effort not in efforts:
        raise ValueError(f"reasoning effort {effort}: {model} takes {', '.join(efforts)}")
    provider = {"type": "bedrock", "api_key_env": KEY, **({"base_url": base_url} if base_url else {})}
    alias = {"provider": "bedrock", "model": model, "max_context_size": m["context"],
             "capabilities": ["image_in", "tool_use"] + (["thinking", "always_thinking"] if efforts else [])}
    alias |= {"max_output_size": m["output"]} if "output" in m else {}
    alias |= {"protocol": m["protocol"]} if "protocol" in m else {}
    alias |= {"support_efforts": efforts, "default_effort": effort} if efforts else {}
    tables = {"providers.bedrock": provider, "providers.bedrock.env": {"AWS_REGION": REGION}, "models.bedrock": alias}
    tables |= {"thinking": {"effort": effort}} if efforts else {}
    tables |= {} if web else {"tools": {"disabled": ["WebSearch", "FetchURL"]}}
    tables["loop_control"] = {"max_attempts_per_step": 30}
    text = 'default_model = "bedrock"\ntelemetry = false\n'
    return text + "".join(f"\n[{t}]\n" + "".join(f"{k} = {json.dumps(v)}\n" for k, v in kv.items()) for t, kv in tables.items())


class KimiCode(HarborKimiCode):
    capabilities = HarborKimiCode.capabilities.model_copy(update={"native_web_tools": True, "reasoning_effort": True})
    MODEL_CONNECTION = ModelConnectionSpec(
        supported_api_formats=[ModelApiFormat.OPENAI_RESPONSES, ModelApiFormat.OPENAI_CHAT_COMPLETIONS],
        api_key_destination_names={"default": KEY})

    @classmethod
    def resolve_model_connection_config(cls, model_name, resolve_env, **kwargs):
        return super(HarborKimiCode, cls).resolve_model_connection_config(model_name, resolve_env, **kwargs)

    @classmethod
    def check_model_credentials(cls, connection, *, kwargs, env, explicit_env=None):
        if not env.get(KEY):
            raise ValueError(f"{KEY} is not set: Kimi Code needs an Amazon Bedrock API key")

    def _runtime_env(self):
        # KIMI_MODEL_* would replace the file's model. Of the AWS account, the container gets the Bedrock key and nothing else.
        env = {k: v for k, v in super()._runtime_env().items() if not k.startswith(("KIMI_MODEL_", "AWS_"))}
        return {**env, KEY: self._get_env(KEY) or ""}

    async def _configure_mcp_servers(self, environment, env):
        o = self.options; model, url = self.model_name.split("/", 1)[-1], o.base_url
        if n := facts(model).get("pictures"):
            code = (Path(__file__).with_name("picture_limit.py")).read_text()
            root, path = re.fullmatch(r"(https?://[^/]+)(/.*)?", url or SERVICE + "/openai/v1").groups()
            await self.exec_as_agent(environment, env=env, command='mkdir -p "$KIMI_CODE_HOME" && cd "$KIMI_CODE_HOME" && '
                                     f'printf %s {shlex.quote(code)} > picture_limit.py && (nohup setsid python3 picture_limit.py {n} {root} {PORT} '
                                     f'> picture_limit.log 2>&1 < /dev/null &) && for i in $(seq 50); do python3 -c "import socket; '
                                     f'socket.create_connection((\'127.0.0.1\', {PORT}), 1)" 2> /dev/null && exit 0; sleep 0.2; done; cat picture_limit.log; exit 1')
            url = f"http://127.0.0.1:{PORT}{path or ''}"
        text = config(model, o.reasoning_effort or "high", not o.disable_web_search, url)
        await self.exec_as_agent(environment, env=env, command='mkdir -p "$KIMI_CODE_HOME" && '
                                 f'printf %s {shlex.quote(text)} > "$KIMI_CODE_HOME/config.toml"')
        await super()._configure_mcp_servers(environment, env)

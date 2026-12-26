"""A minimal agent of your own for RoboDIY Exam, as a Harbor agent class.

The agent gets the task's instruction and a shell in the agent's container (/app/output is the working directory). Here
a model answers each turn with one shell command in a ```bash block; the agent runs it and returns the output, until
the model answers DONE or the turn limit is reached. Replace `ask_model` (or the whole loop) with your own method.

  harbor run -p tasks -a agents.example_agent:ExampleAgent -m openai/gpt-6.2-astra

The agent operates the robot of a live episode with ./robot (or robot_client.py) and designs tools in designs/; what
is graded is the episode, when the agent sends `./robot finish` or its time is up. The task's time limit applies.
"""
import asyncio
import re
from pathlib import Path

from harbor.agents.base import BaseAgent
from harbor.environments.base import BaseEnvironment
from harbor.models.agent.context import AgentContext

SYSTEM = ("You are solving a robotics task in a Linux container. Work in /app/output. Each reply must contain exactly "
          "one shell command in a ```bash block, or the single word DONE after `./robot finish`. "
          "Commands time out after 20 minutes (printing a tool takes several).")
MAX_TURNS = 120
OUTPUT_CHARS = 12000


class ExampleAgent(BaseAgent):
    @staticmethod
    def name() -> str:
        return "robodiy-example-agent"

    def version(self) -> str:
        return "0.1.0"

    async def setup(self, environment: BaseEnvironment) -> None:
        pass

    def ask_model(self, messages):
        """One model call. LiteLLM comes with Harbor; any provider it supports works (model_name = provider/model)."""
        import litellm
        r = litellm.completion(model=self.model_name, messages=messages)
        return r.choices[0].message.content or ""

    async def run(self, instruction: str, environment: BaseEnvironment, context: AgentContext) -> None:
        messages = [{"role": "system", "content": SYSTEM}, {"role": "user", "content": instruction}]
        log = Path(self.logs_dir) / "turns.md"
        for turn in range(MAX_TURNS):
            reply = await asyncio.to_thread(self.ask_model, messages) or "(empty)"      # in a thread: the task's time limit can stop it
            messages.append({"role": "assistant", "content": reply})
            with open(log, "a") as f:
                f.write(f"\n## turn {turn}\n{reply}\n")
            if reply.strip() == "DONE":
                return
            m = re.search(r"```bash\n(.*?)```", reply, re.S)
            if not m:
                messages.append({"role": "user", "content": "Reply with one ```bash block, or DONE."})
                continue
            try:
                res = await environment.exec(command=f"cd /app/output && {m.group(1)}", timeout_sec=1200)
                out = (f"exit code {res.return_code}\n{res.stdout or ''}{res.stderr or ''}")[-OUTPUT_CHARS:]
            except (TimeoutError, RuntimeError) as e:           # the command took more than 20 minutes
                out = f"the command was stopped: {type(e).__name__}: {e}"
            messages.append({"role": "user", "content": out})

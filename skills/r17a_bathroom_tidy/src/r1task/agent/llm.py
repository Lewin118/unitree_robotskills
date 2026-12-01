"""大模型后端：同一套 agent 架构下可切换。

    claude    — Anthropic Messages API（地址 / 凭据：ANTHROPIC_BASE_URL、ANTHROPIC_AUTH_TOKEN）
    deepseek  — DeepSeek（OpenAI 兼容接口；DEEPSEEK_API_KEY，可选 DEEPSEEK_BASE_URL），和 DSH 用同一组环境变量

工作流 settings.agent.backend 选默认后端；命令行 --backend 临时覆盖。
"""
from __future__ import annotations

import os

#: 环境变量 R1_AGENT_MODEL 覆盖当前后端的默认模型
DEFAULT_MODEL = {"claude": "claude-opus-5-5", "deepseek": "deepseek-chat"}


def available() -> dict[str, bool]:
    return {"claude": bool(os.environ.get("ANTHROPIC_AUTH_TOKEN") or os.environ.get("ANTHROPIC_API_KEY")),
            "deepseek": bool(os.environ.get("DEEPSEEK_API_KEY"))}


def chat(backend: str = "claude", model: str | None = None, max_tokens: int = 2000):
    """LangChain 的聊天模型对象（支持 .invoke / .with_structured_output）。"""
    if backend == "claude":
        from langchain_anthropic import ChatAnthropic
        key = os.environ.get("ANTHROPIC_AUTH_TOKEN") or os.environ.get("ANTHROPIC_API_KEY")
        if not key:
            raise RuntimeError("没有 ANTHROPIC_AUTH_TOKEN / ANTHROPIC_API_KEY")
        kw = {"base_url": os.environ["ANTHROPIC_BASE_URL"]} if os.environ.get("ANTHROPIC_BASE_URL") else {}
        return ChatAnthropic(model=model or os.environ.get("R1_AGENT_MODEL") or DEFAULT_MODEL["claude"], api_key=key, max_tokens=max_tokens, timeout=90, max_retries=1, **kw)
    if backend == "deepseek":
        from langchain_openai import ChatOpenAI
        key = os.environ.get("DEEPSEEK_API_KEY")
        if not key:
            raise RuntimeError("没有 DEEPSEEK_API_KEY（DSH 也用它）：export DEEPSEEK_API_KEY=sk-...")
        return ChatOpenAI(model=model or os.environ.get("R1_AGENT_MODEL") or DEFAULT_MODEL["deepseek"], api_key=key, max_tokens=max_tokens, timeout=90, max_retries=1,
                          base_url=os.environ.get("DEEPSEEK_BASE_URL", "https://api.deepseek.com"))
    raise ValueError(f"未知后端 {backend}，可选 claude / deepseek")


def structured(backend: str, schema: dict, max_tokens: int = 1500):
    """按 JSON schema 出结构化结果的模型。claude 用原生 json_schema 输出（opus 5.5 不支持强制工具调用）；deepseek 用函数调用。"""
    method = "json_schema" if backend == "claude" else "function_calling"
    return chat(backend, max_tokens=max_tokens).with_structured_output(schema, method=method)

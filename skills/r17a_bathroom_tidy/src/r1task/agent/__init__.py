"""Agent 层：一套机器人工具（tools）、两个编排后端。

    tools.py       机器人能力的唯一出口（看、整理一件、杯子归位、收回、读 / 改工作流、问人），带机械臂锁
    graph.py       LangGraph 业务工作流（prepare → choose → act → review → finish），参数来自 config/workflow.json
    tune.py        一句话微调工作流（模型出 patch，校验通过才落盘）
    llm.py         模型后端：claude / deepseek
    mcp_server.py  把 tools 以 MCP 暴露给 DSH（DeepSeek Harness）：config/dsh/r1-robot.cordis.yml

依赖见 requirements.txt（langgraph / langchain / mcp / anthropic）：
    scripts/py -m r1task.agent --help
"""

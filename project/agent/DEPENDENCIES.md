# Agent dependencies

Claude-written (2026-11-20). Nothing new is needed in the shared image: the
agent uses what `rosa-ws-ros2:latest` already has (jpl-rosa 1.0.10,
langchain-ollama 0.3.10, langchain-mcp-adapters 0.1.14, mcp 1.30.0, PyYAML,
pytest 6.2.5, rclpy and the Humble message packages).

Note for the image: the installed anyio 4 registers a pytest plugin that
needs a newer pytest than 6.2.5. `project/agent/pytest.ini` turns it off with
`-p no:anyio`; other workstreams running pytest in the same image need the
same flag (or a newer pytest).

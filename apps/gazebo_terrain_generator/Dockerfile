FROM python:3.12-slim

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    UV_PROJECT_ENVIRONMENT=/opt/venv \
    GAZEBO_TERRAIN_OUTPUT_PATH=/data

WORKDIR /app

RUN apt-get update \
    && apt-get install --no-install-recommends -y libxcb1 libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir uv

COPY pyproject.toml uv.lock README.md ./
RUN uv sync --frozen --no-dev --no-install-project

COPY scripts ./scripts
COPY templates ./templates

EXPOSE 8080
VOLUME ["/data"]

CMD ["/opt/venv/bin/python", "scripts/server.py"]

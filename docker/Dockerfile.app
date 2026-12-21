# Runtime image: C++ engine server + FastAPI + built React UI. Multi-stage, non-root.
FROM node:20-slim AS web
WORKDIR /w
COPY web/package*.json ./
RUN npm ci --no-audit --no-fund
COPY web/ ./
RUN npm run build

FROM ubuntu:22.04 AS engine
RUN apt-get update && apt-get install -y --no-install-recommends build-essential cmake git ca-certificates && rm -rf /var/lib/apt/lists/*
WORKDIR /src
COPY CMakeLists.txt ./
COPY engine engine
COPY apps apps
COPY bench bench
COPY tests tests
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFF_BUILD_BENCH=OFF && cmake --build build -j4 --target ff_server

FROM python:3.12-slim
RUN useradd -m ff
WORKDIR /app
COPY python/requirements.txt python/requirements.txt
RUN pip install --no-cache-dir -r python/requirements.txt
COPY python python
COPY scenarios scenarios
COPY results results
COPY --from=engine /src/build/ff_server build/ff_server
COPY --from=web /w/dist web/dist
USER ff
ENV FF_SERVER=/app/build/ff_server
EXPOSE 8000
HEALTHCHECK --interval=15s --timeout=3s --retries=3 CMD python -c "import urllib.request;urllib.request.urlopen('http://127.0.0.1:8000/api/health')" || exit 1
CMD ["uvicorn", "fleetforge_api.app:app", "--app-dir", "python", "--host", "0.0.0.0", "--port", "8000"]

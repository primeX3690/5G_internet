FROM python:3.12-slim
WORKDIR /app
COPY pyproject.toml README.md ./
COPY src ./src
COPY models ./models
RUN pip install --no-cache-dir ".[api]"
ENV NTN_RISK_MODEL=/app/models/risk_v0.npz
# secure by default: mount certs (server.pem, server.key, optional ca.pem) and tokens.json at /certs
CMD ["python", "-m", "ntn_engine.rpc.server", "--host", "0.0.0.0", "--port", "50051", "--cert", "/certs/server.pem", "--key", "/certs/server.key", "--tokens", "/certs/tokens.json"]

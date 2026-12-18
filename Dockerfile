FROM python:3.12-slim
RUN apt-get update && apt-get install -y --no-install-recommends libgomp1 libgl1 libegl1 libx11-6 libusb-1.0-0 libidn2-0 libtbb12 zstd && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt
COPY hangarscan hangarscan
COPY config config
COPY server server
COPY web web
COPY run_local.py .
# data/ (hangar STL) and jobs/ are mounted at run time
ENV HANGARSCAN_JOBS=/app/jobs
EXPOSE 8150
CMD ["uvicorn", "server.app:app", "--host", "0.0.0.0", "--port", "8150"]

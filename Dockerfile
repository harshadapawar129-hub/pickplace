FROM ros:lyrical-ros-core
RUN apt-get update && apt-get install -y --no-install-recommends \
    mosquitto mosquitto-clients python3-paho-mqtt && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY *.py *.xml run.sh ./
CMD ["bash", "/app/run.sh"]

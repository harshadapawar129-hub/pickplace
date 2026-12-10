FROM ros:lyrical-ros-core
RUN apt-get update && apt-get install -y --no-install-recommends \
    mosquitto mosquitto-clients python3-paho-mqtt ros-lyrical-ur-robot-driver ros-lyrical-vision-msgs ros-lyrical-tf2-ros-py ros-lyrical-tf2-geometry-msgs && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY *.py *.xml run.sh ./
CMD ["bash", "/app/run.sh"]

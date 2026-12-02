# rosbridge for the web console, on top of the drone workspace image (build that first: `make docker` there).
# BASE=drona-web:foxy (the image of versions 1 to 3, if present) already has rosbridge: then nothing is downloaded.
ARG BASE=magis-sim:foxy
FROM ${BASE}

RUN [ -d /opt/ros/foxy/share/rosbridge_server ] \
    || { apt-get update && apt-get install -y --no-install-recommends ros-foxy-rosbridge-suite && rm -rf /var/lib/apt/lists/*; }

COPY fastdds_udp.xml /etc/drona-web/fastdds_udp.xml
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/etc/drona-web/fastdds_udp.xml

# The controller writes up to 15 log lines at once (4 drones changing state). rosbridge keeps only 10 per subscription, so
# the page lost lines and showed old states. A longer queue for /rosout only: other topics must not build up a backlog.
RUN f=/opt/ros/foxy/lib/python3.8/site-packages/rosbridge_library/internal/subscribers.py \
    && sed -i 's|^            depth=10,$|            depth=500 if topic == "/rosout" else 10,|' "$f" \
    && grep -q 'depth=500 if topic == "/rosout"' "$f"

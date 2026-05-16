#!/usr/bin/env bash
set -euxo pipefail

export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y python3-pip net-tools jq

systemctl enable --now docker
usermod -aG docker ubuntu || true

cat >/etc/systemd/system/carla-server.service <<'UNIT'
[Unit]
Description=CARLA simulator server in Docker
After=docker.service network-online.target
Requires=docker.service
Wants=network-online.target

[Service]
Type=simple
Restart=always
RestartSec=10
TimeoutStartSec=0
ExecStartPre=-/usr/bin/docker rm -f carla-server
ExecStartPre=/usr/bin/docker pull carlasim/carla:0.9.16
ExecStart=/usr/bin/docker run --rm --name carla-server --privileged --gpus all --net=host carlasim/carla:0.9.16 /bin/bash ./CarlaUE4.sh -RenderOffScreen -nosound -world-port=2000
ExecStop=/usr/bin/docker stop carla-server

[Install]
WantedBy=multi-user.target
UNIT

systemctl daemon-reload
systemctl enable --now carla-server.service

cat >/home/ubuntu/check-carla.sh <<'CHECK'
#!/usr/bin/env bash
set -euo pipefail
echo "nvidia-smi:"
nvidia-smi || true
echo
echo "CARLA container:"
docker ps --filter name=carla-server
echo
echo "CARLA service:"
systemctl --no-pager status carla-server.service
CHECK
chmod +x /home/ubuntu/check-carla.sh
chown ubuntu:ubuntu /home/ubuntu/check-carla.sh

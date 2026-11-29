# Rehearsing the robot bring-up without the robot

Any Linux machine with Docker that you can SSH into stands in for the B2's computer; on a Mac
with Apple Silicon, a [colima](https://github.com/abiosoft/colima) VM is one (same CPU
architecture as the Jetson, so the real images build and run, without a GPU).

```bash
brew install colima docker docker-compose docker-buildx     # once
colima start --cpu 6 --memory 10 --disk 80 --arch aarch64
colima ssh-config > /tmp/vm-ssh-config
```

In `deploy/robot/robot.env`, for the rehearsal only:

```
ROBOT_SSH=colima
ROBOT_SSH_OPTIONS=-F /tmp/vm-ssh-config
OPENAI_API_KEY=sk-anything
APP_RUNTIME=runc
```

Stand-in sensor drivers (simulation data: a test pattern, a flat wall, a ring of lidar points), as
a host-like process with the VM user's id; add `-e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` to play
drivers that run on CycloneDDS:

```bash
docker build --network host -f deploy/robot/Dockerfile.relay -t ultron-relay:humble .
docker run -d --rm --name standin-drivers --network host --ipc host --user "$(colima ssh -- id -u)":1000 \
    -e ROS_DOMAIN_ID=1 -e HOME=/tmp -v "$PWD":/app:ro --entrypoint bash ultron-relay:humble \
    -c "source /opt/ros/humble/setup.bash; exec python3 /app/deploy/robot/standin/fake_drivers.py"
```

Then everything as on the robot: `scripts/robot up`, `scripts/robot`, `scripts/robot check`, ...
Afterwards: `scripts/robot down`, `docker rm -f standin-drivers`, `colima stop`, and put
`ROBOT_SSH=b2` and the real key back into `robot.env`.

What the rehearsal cannot show: the Orin's GPU inside the container, the real drivers' DDS
behaviour, and the network between laptop and robot.

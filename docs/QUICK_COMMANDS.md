# Quick commands: B2 mapping and exploration

Run everything on the laptop from the repository root (`cd ~/site-safety-patrol-ULTRON`), not inside
Docker. The scripts start the robot container themselves. The dashboard is **http://localhost:8000**.
It opens in German. The language button switches to English. Buttons are given here as English / German.

Needs the robot image once: `scripts/robot.sh build`. Check with `docker images | grep ultron-robot`.

**OpenAI key (optional), for the Ask tab and object checks.** Put it in a file `.env` in the repo folder. The
file is ignored by git, never goes into the image, and should never be pasted into a chat:

```bash
echo 'OPENAI_API_KEY=sk-...' > .env && chmod 600 .env
```

| | Without a key (free mode) | With a key |
|---|---|---|
| Objects (ladders and so on) found while mapping | Yes, by the detector | Yes, and checked by the vision model |
| Ask tab | Template answers with the robot's photos | Answers written by the model from the same facts and photos |
| Ladder inspection sheets | No | Yes |
| Cost | None: no model calls | OpenAI API calls (paid) |

## 1. Map from a recording, then Nav2 goals on it (no robot)

```bash
scripts/replay_demo.sh ~/data/b2_real/all_20261128_214907
```

1. Open the dashboard. The map builds live as the recording plays (about 4.5 minutes). The Robot tab shows
   the recording's camera and depth images.
2. When the recording ends, the map is saved to `runs/maps/replay-<date>`.
3. At "3/3 navigation", reload the page and wait for the robot to appear.
4. **Robot / Roboter** tab: **Send the robot somewhere / Roboter irgendwo hinschicken**, then tap the plan
   and drag towards where it should face. A stand-in robot drives there.

5. **Ask / Fragen** tab: ask about the site, for example "Where are the ladders?", "Wo sind die Leitern?",
   "Is the site safe against fire?" or "What changed?". Each answer shows the objects on the plan with the
   robot's photos, and when they were first and last seen. It works from step 3 on, and in any later
   session, because the memory is kept in `runs/robot/data`.

Options: `--name NAME` for the map name, `--rate 2.0` to play twice as fast.

Each run adds a patrol to the memory, so "What changed?" compares runs. To start from an empty memory:
`rm -rf runs/robot/data`.

Stop with **Ctrl+C**. If you stop during mapping, the map so far is saved first.

## 2. Exploration on the dashboard (no robot)

A stand-in robot explores the room of a saved map, starting from an empty map:

```bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
scripts/explore.sh --standin --world all_20261128_2d --name my_explore
```

1. Open the dashboard and wait for the robot to appear on the plan (a few seconds).
2. **Draw a no-cross line across every doorway first.** **Block an area / Bereich sperren**, then tap points
   across the door, into both walls, and double-tap (or Done) to finish. Without it, the robot drives out through the door
   into an area with almost no walls, loses its position and stops.
3. Press **Let it look around / Umschauen lassen**. The map grows as the robot drives. It finishes in about
   3 minutes and shows that it is done.
4. **Ctrl+C** saves the map to `runs/maps/my_explore` and stops everything.

`--world` is any saved map in `runs/maps/`, for example one made by step 1. The robot starts where that
map's mapping run started.

## 3. Navigation on a saved map (no robot)

```bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
scripts/navigation.sh --standin --map all_20261128_2d
```

**Send the robot somewhere / Roboter irgendwo hinschicken**, then drag on the plan. **Ctrl+C** stops.

## On the real robot (later, on the Jetson)

| Command | What it does |
|---|---|
| `scripts/mapping.sh --name NAME` | Live map while you drive with the remote. Never moves the robot. Ctrl+C saves |
| `scripts/navigation.sh --map NAME` | Localise on a saved map, goals from the dashboard. Dry run: nothing moves |
| `scripts/explore.sh --name NAME` | Exploration. Dry run: nothing moves |

Motion needs `--motion --operator NAME --confirm-rc-priority --confirm-estop --confirm-clear-zone` and
`ULTRON_B2_INTERFACE`. Follow [FIRST_MOTION.md](FIRST_MOTION.md) and the
[hardware plan](B2_HARDWARE_TEST_PLAN.md) first.

## Handy

```bash
ls runs/maps/                      # saved maps (latest -> the newest)
scripts/robot.sh status            # what runs, topic rates, dashboard
scripts/robot.sh logs nav -f       # a process's log: dashboard bridge odometry nav standin frames relay
scripts/robot.sh savemap NAME      # save the current map by hand (mapping or exploration)
scripts/robot.sh down              # stop everything if a script was killed
```

Something left running from another terminal? `docker ps` shows `ultron`; `scripts/robot.sh down` stops it.

All stand-in runs use ROS domain 77, localhost only. The stand-in refuses any other network, so it can never
publish a fake lidar onto the robot's network.

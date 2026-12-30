# FernAssist

An early prototype of a language-model-guided assistive robot: a phrase from an AAC (augmentative and alternative communication) device goes in, and a robot action comes out, with Isaac Sim as the target simulator.

It was built in summer 2025. The idea was carried further in [TalkrBot](https://github.com/VedSoni-dev/TalkrBot), which is the one to read first.

## Layout

| Path | What it is |
|---|---|
| `scripts/aac_listener.py` | AAC input, with a built-in mock source |
| `scripts/llm_interpreter.py` | Phrase to structured action, with context memory. Falls back to canned responses when no model is configured |
| `scripts/detect_objects.py` | YOLOv8 object detection |
| `scripts/robot_controller.py` | Structured action to robot commands |
| `scripts/feedback_module.py` | Speech and visual feedback |
| `scripts/ros_bridge_utils.py` | Bridge between ROS topics and Isaac Sim |
| `scripts/sim_runner.py` | Loads a scene and robots in Isaac Sim and runs the pipeline |
| `ros2_ws/src/fernassist` | Message, service and action definitions, launch files and configuration |
| `docs/architecture.md` | Design notes |

## Try it

```bash
git clone https://github.com/VedSoni-dev/LLM-Guided-Robot-Agent.git
cd LLM-Guided-Robot-Agent
pip install -r requirements.txt
python simple_demo.py
```

`simple_demo.py` is a scripted walkthrough of the pipeline: it prints each stage and calls no model or robot.

`sim_runner.py` also needs ROS 2 and an Isaac Sim Python environment.

## Status

Not maintained, and not finished. Most nodes in `scripts/` use the ROS 1 client (`rospy`), while `sim_runner.py` and the package in `ros2_ws` target ROS 2, so the full pipeline does not run end to end as it stands.

## License

MIT, see [LICENSE](LICENSE).

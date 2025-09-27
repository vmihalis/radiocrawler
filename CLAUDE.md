# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Repository Overview

This is the Picrawler Python library for controlling a quadruped spider robot on Raspberry Pi. The repository contains the core robot control library, example scripts, and GPT-enhanced interactive features.

## Project Structure

### Core Library (`picrawler/`)
- `picrawler.py` - Main robot control class with kinematics, movement patterns, and gait generation
- `__init__.py` - Package entry point exposing the main Picrawler class
- `version.py` - Version information

### Examples (`examples/`)
Contains demonstration scripts for various robot behaviors:
- `keyboard_control.py` - Manual WASD keyboard control
- `move.py`, `do_step.py` - Basic movement examples
- `emotional_robot.py`, `bull_fight.py` - Complex behavioral examples
- `calibration/` - Servo calibration utilities
- `preset_actions.py` - Pre-defined action sequences

### GPT Integration (`gpt_examples/`)
OpenAI-powered interactive robot control:
- `gpt_spider.py` - Main GPT-enabled control script with voice/text input
- `openai_helper.py` - OpenAI API wrapper for chat, STT, and TTS
- `keys.py` - API key configuration (requires setup)
- `preset_actions.py`, `utils.py` - Action definitions and utilities

## Development Commands

### Installation
```bash
sudo python3 setup.py install
```

### Dependencies
Core dependencies (from setup.py):
- `robot_hat>=2.0.0` - Hardware abstraction layer
- `readchar` - Keyboard input handling

Additional dependencies for GPT features:
- OpenAI Python SDK
- `speech_recognition` - Voice input
- `vilib` - Camera/video processing
- `cv2` (OpenCV) - Image processing

### Running Examples
```bash
# Basic keyboard control
python3 examples/keyboard_control.py

# GPT-enabled voice control (requires API keys in gpt_examples/keys.py)
cd gpt_examples
python3 gpt_spider.py

# GPT with keyboard input instead of voice
python3 gpt_spider.py --keyboard

# GPT without camera input
python3 gpt_spider.py --no-img
```

## Architecture

### Robot Control System
The `Picrawler` class inherits from `robot_hat.Robot` and implements:
- **Coordinate System**: Polar-to-Cartesian coordinate conversion for leg positioning
- **Kinematics**: Forward/inverse kinematics with leg constraints and limits
- **Movement Patterns**: Pre-defined gaits (forward, backward, turn, wave, etc.)
- **Action System**: High-level actions composed of coordinate sequences

### GPT Integration Architecture
- **Multi-threaded Design**: Separate threads for actions, LED control, and speech
- **Input Modes**: Voice recognition or keyboard input
- **Vision Integration**: Optional camera input for context-aware responses
- **Action Mapping**: Natural language commands mapped to robot actions via OpenAI Assistant

### Configuration
- Robot hardware configuration stored in `/opt/picrawler/picrawler.config`
- Servo pin mapping: `[9, 10, 11, 3, 4, 5, 0, 1, 2, 6, 7, 8]` for 12 servos (4 legs × 3 joints)
- Coordinate limits and joint constraints defined in `Picrawler` class

## Key Classes and Methods

### Picrawler Class
- `do_action(motion_name, step, speed)` - Execute predefined actions
- `do_step(_step, speed)` - Execute single movement step
- `coord2polar(coord)` / `polar2coord(angles)` - Coordinate system conversion
- `set_angle(angles_list, speed)` - Set servo angles with constraint checking

### MoveList Class
Nested class containing all predefined movement patterns:
- Basic gaits: `forward`, `backward`, `turn_left`, `turn_right`
- Special actions: `wave`, `push_up`, `dance`, `look_up`, `look_down`
- Body positioning: `rotate_body_absolute_x/y`, `move_body_absolute`

## Testing and Development

This project appears to be primarily example-driven. Test robot functionality by running example scripts. Always ensure the robot is in a safe environment before testing movement commands.

For GPT integration testing, ensure valid OpenAI API keys are configured in `gpt_examples/keys.py` before running GPT-enabled examples.
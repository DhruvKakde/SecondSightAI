# For vision:

- We will use ESP-32 Cam module, because it supports small AI models like Yolov8n.
- We will communicate to ShrikeLite with UART, because it is a simple protocol, just one send and one receive, so serial communication will be easy. 
- Since ESP will not need anything else, so it will be in deep sleep when not in use, eg, the user is standing, or no movement. 

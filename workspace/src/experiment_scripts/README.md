## Run approch client
```
python3 approach_object_client.py --ros-args -p object_id:=bin -p use_current_heading:=true
```

## Run Dummy /objects publishger
```
python3 dummy_object_publisher.py --ros-args       -p offset_x:=0.6 -p offset_y:=-0.1
```
```
python3 dummy_object_publisher.py --ros-args       -p offset_x:=1.2 -p offset_y:=-0.3 -p offset_yaw:=0.5
```

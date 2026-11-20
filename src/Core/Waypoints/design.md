# Waypoints Dir design
### Path
```cpp
Path {
    // contains an array of Waypoints
}

Waypoint // inherits from Pose

GoalPose // inherits from Pose

Pose {
    // Point (Vector3f) position (an x,y,z vector)
    // Quaternion orientation (w, x, y, z orientation)
}

```

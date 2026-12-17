# Point Cloud Labeling Tool - Controller Support

## Overview
This tool has been updated to support **Meta Quest/Oculus Rift controllers** in addition to the original Vive controller support.

## Controller Button Mapping

### Input Events Architecture
The tool uses the VR abstraction layer (`libs/vr/`) which automatically translates hardware-specific button presses into a unified VR key event system. This means the same application code works with multiple VR controllers.

### Meta Quest / Oculus Rift Controllers

#### Left Controller
- **A Button** or **Joystick Press**: Undo last operation
- **Joystick Up**: Switch to next interaction mode (cycle: LABELING → TELEPORT → CONFIG → LABELING)
- **Joystick Down**: Switch to previous interaction mode
- **Joystick Left**: Copy selected points to clipboard (in LABELING mode)
- **Joystick Right**: (reserved for future use)
- **Grip Button**: Scaling (hold while moving hand to scale point cloud)

#### Right Controller
- **B Button** or **Joystick Press**: 
  - In LABELING mode with selection tool: Label points in wireframe box / confirm box selection
  - In LABELING mode with brush tool: Copy selected points to clipboard
  - In CONFIG mode: Apply spacing correction
- **Joystick Up**: Move forward (in TELEPORT mode)
- **Joystick Down**: Move backward (in TELEPORT mode)
- **Joystick Left**: 
  - In LABELING mode with brush: Cycle to previous shape
  - In LABELING mode with selection: Clear selection
- **Joystick Right**: 
  - In LABELING mode with brush: Cycle to next shape
  - In LABELING mode with selection: Toggle constraint mode
- **Grip Button**: 
  - In LABELING mode with brush and plane shape: Invert plane selection
  - In LABELING mode with selection: Toggle constraint mode
  - In TELEPORT mode: Execute teleport
  - In CONFIG mode: Switch config tool

### Legacy Vive Controller Support
The code maintains backward compatibility with Vive controllers through the same abstraction layer. Vive touchpad swipes are handled via `EID_STICK` events which provide analog stick data.

## Interaction Modes

### 1. LABELING Mode
Label points in the point cloud using various selection primitives.
- **Selection Tools**:
  - **Sphere**: Round brush for selecting points
  - **Cuboid**: Box-shaped selection
  - **Plane**: Cutting plane selection
  - **Selection Tool**: Wireframe box with two-point confirmation

### 2. TELEPORT Mode
Move around the virtual environment.
- Use joystick up/down on right controller to move
- Grip button on right controller to set teleport destination
- Menu button on left controller to store/reset position

### 3. CONFIG Mode
Configure rendering parameters (point size, CLOD factor, point spacing).
- Joystick left/right to adjust parameters
- Grip button to switch between Point Spacing Probe and CLOD Parameters

## Implementation Details

### Key Changes from Vive to Meta Quest
1. **Button Mapping**: 
   - `VR_MENU` → `VR_A` (left) / `VR_B` (right)
   - `VR_DPAD_*` events are still supported but primarily receive input from `EID_STICK` events on Meta Quest

2. **Joystick Input**:
   - Meta Quest joystick analog values are converted to directional events by the VR framework
   - The tool listens to both discrete button events (`VR_A`, `VR_B`) and continuous stick events (`EID_STICK`)

3. **Physical Label Positioning**:
   - UI labels showing button hints remain positioned for visual reference
   - Label positions reference Vive controller geometry but are approximate for Meta Quest

### Code References
- Button event handling: `pointcloud_labeling_tool::handle()` method (line ~2127)
- Stick input handling: `pointcloud_labeling_tool::handle()` method (line ~2320+)
- VR state setup: `pointcloud_labeling_tool::init()` method
- Controller label updates: `pointcloud_labeling_tool::update_controller_labels()` method

## Verified Hardware
- Meta Quest 2/3 controllers
- Meta Quest Pro controllers
- Oculus Rift S controllers
- (Any OpenVR-compatible controller should work via the VR abstraction layer)

## Troubleshooting

### Controller Input Not Responding
1. Check VR headset is properly connected and tracked
2. Verify OpenVR drivers are installed and up to date
3. Ensure controller batteries are not depleted
4. Try resetting the HMD connection

### Buttons Mapped Differently Than Expected
- Some VR runtime versions may have different button mappings
- Check the VR input system logs in the application console
- Verify you're using the correct controller (left vs right)

## Future Improvements
- Dynamic button remapping based on detected controller type
- Per-device visual indicators for button labels
- Support for additional VR controllers (HP Reverb, Valve Index, etc.)

## Related Files
- `pointcloud_labeling_tool.cxx/h`: Main tool implementation
- `controller_labels.cxx/h`: UI label management
- `libs/vr/`: VR abstraction layer
- `libs/cg_vr/vr_server.cxx`: VR key event mapping


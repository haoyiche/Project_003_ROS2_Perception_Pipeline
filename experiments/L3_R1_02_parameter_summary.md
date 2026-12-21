# L3-R1-02 ROS2 Parameter

## 1. Environment

- Windows + WSL2 Ubuntu 24.04
- ROS2 Jazzy
- C++ / rclcpp / colcon
- Manual experiment ROS_DOMAIN_ID=67
- Automated test ROS_DOMAIN_ID=68

## 2. Core Knowledge

- Parameter declaration, static typing and default values
- Startup snapshot versus runtime parameter reading
- Dynamic publishing control
- CLI YAML-based type inference
- Application-level parameter validation
- Parameter callback handle lifetime
- YAML startup configuration and reproducibility

## 3. Experimental Evidence

| Experiment | Actual result | Status |
|---|---|---|
| EXP007 | Snapshot unchanged; dynamic reading updated | PASS |
| EXP008 | ON/OFF/ON; publisher retained; 4.988 Hz after recovery | PASS |
| EXP009 | Wrong types rejected; empty string accepted before validation | PASS |
| EXP010 | Empty string rejected; previous valid value retained | PASS |
| T02-A | YAML parameters loaded and published | PASS |
| T02-B | Valid runtime update and invalid value rejection | PASS |
| T02-C | YAML values restored after restart | PASS |
| T02-D | Invalid startup configuration rejected, exit code 1 | PASS |

## 4. Key Engineering Conclusions

- Parameter update success does not guarantee business behavior changes.
- Publisher existence does not imply active message publishing.
- Type correctness does not imply business validity.
- Validation callbacks should not modify external business state.
- Runtime parameter changes are not automatically persisted.
- Startup and runtime configuration paths both require validation.

## 5. Debug Records

### WSL startup failure

ERROR_NO_SYSTEM_RESOURCES occurred before compilation.
WSL shutdown and restart restored operation.
The original resource failure root cause was not established.

### PowerShell and Bash syntax mismatch

Bash commands were entered into Windows PowerShell.
Entering Ubuntu WSL resolved the parser error.

### EXP010 validation failure

Initial inspection found:
- Missing validation callback in the C++ source.
- Incorrect CMake target dependency placement.
- Previously installed EXP008 executable.

Source validation and CMake dependencies were corrected.
The focused runtime retest passed.

## 6. Automated Verification

Command:

    bash tests/test_r1_parameter.sh

Observed on 2026-12-21:

    PASS_T02_A
    PASS_T02_B
    PASS_T02_C
    INVALID_STARTUP_EXIT_CODE=1
    PASS_T02_D
    T02_ALL_SCENARIOS_PASS

One automated script with four passing scenarios.

## 7. Limitations

- No strict real-time scheduling guarantee.
- OFF-state timer execution count was not independently measured.
- Parameter update latency was not independently measured.
- Concurrent parameter update behavior was not tested.
- Whitespace-only strings are not rejected by the current rule.
- T02 was executed in the existing WSL environment.
- The final T02 does not repeat every earlier manual regression.
- Git delivery remains pending until verified.

## 8. Deliverables

- ros2_ws/src/l3_r1_cpp/src/l3_talker_param.cpp
- ros2_ws/src/l3_r1_cpp/CMakeLists.txt
- ros2_ws/src/l3_r1_cpp/package.xml
- config/l3_talker_param.yaml
- tests/test_r1_parameter.sh

## 9. Next Step

Complete Git delivery and proceed to ROS2 Service / Action.

## 10. Prior Predictions and Evidence

### EXP007

Prior prediction:
- Startup snapshot remains unchanged after parameter updates.
- Dynamic reading reflects the updated parameter.
- Restart without an override restores the default value.

Observed:
- A: parameter = Depth ready; message = RGBD ready.
- B: parameter = Depth ready; message = Depth ready.
- Restart restored RGBD ready.

### EXP008

Prior prediction:
- Disabling publication stops new business messages.
- Publisher count remains 1.
- Re-enabling publication requires no node restart.
- The dynamic switch must be read during callbacks.

Observed:
- OFF: Publisher count = 1.
- No message received within the 4-second observation window.
- Echo timeout exit code = 124.
- Recovered observed receiving rate = 4.988 Hz.
- OFF-state timer frequency was not independently measured.

### EXP009

Prior prediction:
- String assigned to bool is rejected.
- Integer assigned to string is rejected.
- Empty string is accepted without business validation.

All three predictions matched the observed results.

These predictions were submitted before execution
in the AI Lab learning conversation.

### EXP010 and T02

- Runtime empty-string rejection preserved the valid value.
- Invalid startup YAML produced exit code 1.
- One automated script covered four passing scenarios.
- No additional independent prediction is claimed.

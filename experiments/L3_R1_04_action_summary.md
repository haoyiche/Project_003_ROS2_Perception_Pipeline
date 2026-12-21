# L3-R1-04 ROS2 Action

## 1. Objective

Implement a simulated object localization action
with feedback, cancellation and task recovery.

## 2. Interface

- Package: l3_interfaces
- Type: l3_interfaces/action/LocateObject
- Action: /l3/locate_object
- Server: l3_action_server
- Client: l3_action_client

Goal:
- int32 steps

Result:
- int32 completed_steps
- string message

Feedback:
- int32 completed_steps
- float32 progress

## 3. Core Knowledge

- Custom interfaces and ROSIDL code generation
- Goal / Feedback / Result
- Goal acceptance and rejection
- GoalHandle and task lifecycle
- Action state machine
- Single-threaded Executor
- Timer-based incremental execution
- Cooperative cancellation
- Task exclusivity and recovery

## 4. EXP012 Prior Prediction

Submitted before the initial T04 execution:

After feedback for step 2, requesting cancellation
does not guarantee that completed_steps equals 2.

Asynchronous communication and executor scheduling
may allow additional steps before cancellation.

Observed:
- Cancellation after step 2 completed at step 2.
- Initial cancellation log interval: 204.249 ms.
- Prediction is consistent with observations.
- Completion beyond step 2 was not observed.

## 5. Active Modification

Separated server rejection logs:

- GOAL_REJECTED_BUSY
- GOAL_REJECTED_INVALID_STEPS

Preserved existing single-task execution policy.

Extended T04 to verify concurrent goal rejection
and recovery after cancellation.

## 6. T04 Automated Verification

Command:

    bash tests/test_r1_action.sh

| Scenario | Result | Exit code |
|---|---|---|
| T04-A | Action unavailable | 4 |
| T04-B | Invalid goal rejected | 3 |
| T04-C | SUCCEEDED, 12 steps | 0 |
| T04-D | CANCELED, 2 steps | 6 |
| T04-E | ABORTED, 3 steps | 2 |
| T04-F | Busy goal rejected | 3 |
| T04-G | New task succeeded, 4 steps | 0 |

Final marker:

    T04_ALL_SCENARIOS_PASS

One automated script with seven passing scenarios.

Both ROS2 packages built successfully.
Final incremental build summary: 6.80 s.

## 7. Task Recovery Evidence

- Goal A: 40 steps.
- Goal B: rejected while A was active.
- Goal A: canceled after 32 steps.
- Goal C: accepted without server restart.
- Goal C: completed all 4 steps.

Observed cancellation callback log to terminal log:
203.867 ms.

Observed canceled terminal log to next acceptance:
268.057 ms.

These are event intervals, not real-time guarantees.

## 8. Engineering Conclusions

- Goal acceptance does not imply task success.
- Cancellation acceptance does not imply termination.
- Client timeout does not imply cancellation.
- Long callbacks can block executor scheduling.
- Short callbacks provide cancellation checkpoints.
- Terminal cleanup must release the busy state.
- Feedback is not a substitute for the final result.
- Rejection reasons improve observability.

## 9. Transfer Assessment

The learner explained asynchronous cancellation,
executor scheduling and possible extra completed steps.

Identified cancellation checkpoints around expensive
perception operations and resource management concerns.

Conceptual transfer: PASS.
Guided implementation and modification: PASS.
Independent implementation from scratch: not assessed.

## 10. Limitations

- Simulated task, not actual FoundationPose inference.
- No physical robot or GPU cancellation validation.
- No strict real-time guarantee.
- No multi-threaded executor stress test.
- No large-scale concurrent goal stress test.
- Missing first feedback in one successful run;
  root cause not investigated.
- Additional steps after step-2 cancellation
  were predicted but not observed.
- Git delivery pending verification.

## 11. Next Step

L3-R2: RGB-D perception node integration.

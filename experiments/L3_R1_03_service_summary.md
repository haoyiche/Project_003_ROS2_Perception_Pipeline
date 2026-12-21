# L3-R1-03 ROS2 Service

## 1. Objective

Implement a C++ perception status service with
explicit business results and bounded response waiting.

## 2. Interface

- Service: /l3/get_perception_status
- Type: std_srvs/srv/Trigger
- Server: l3_service_server
- Client: l3_service_client

## 3. Core Knowledge

- Request / Response
- Service discovery
- Service callback and executor
- Async request and Future
- Discovery timeout versus response timeout
- Pending request cleanup
- Communication success versus business success
- Timeout does not imply server-side cancellation

## 4. Parameters

| Parameter | Default | Purpose |
|---|---|---|
| perception_ready | true | Simulated readiness |
| test_delay_ms | 0 | Startup fault injection |
| response_timeout_ms | 2000 | Client response timeout |

Client response timeout valid range: 1-10000 ms.

## 5. EXP011 Prior Predictions

Predictions submitted before execution:

- 2000 ms timeout: RC=4.
- 5000 ms timeout: RC=0.
- Server processing duration: approximately unchanged.

Controlled condition:
Server delay fixed at 4000 ms.

Actual results:

| Client timeout | Exit code | Server duration |
|---|---|---|
| 2000 ms | 4 | 4.002869 s |
| 5000 ms | 0 | 4.005592 s |

Measured difference: 0.002722 s.
All three predictions verified.

## 6. T03 Automated Verification

Command:

    bash tests/test_r1_service.sh

Results:

- T03-A: Service unavailable, RC=3.
- T03-B: Normal response, RC=0.
- T03-C: Business rejection, RC=2.
- T03-D: Response timeout, RC=4.
- T03-E: Extended timeout, RC=0.
- T03-F: Invalid configuration, RC=1.

Final observed markers:

    SERVER_DURATION_COMPARISON_PASS
    EXP011_ALL_PREDICTIONS_VERIFIED
    T03_ALL_SCENARIOS_PASS

One automated script with six passing scenarios.

## 7. Engineering Conclusions

- A business rejection is a valid service response.
- Client timeout does not cancel server execution.
- Pending request cleanup is not remote cancellation.
- Timeout configuration affects client waiting,
  not server computation speed.
- Non-idempotent operations require careful retry design.
- Long-running cancellable tasks should consider Action.

## 8. Limitations

- Simulated perception readiness, not actual RGB-D inference.
- Blocking sleep is for fault injection only.
- Timing comparison contains two observations.
- No independent client latency measurement.
- No concurrent request stress test.
- No strict real-time or physical safety validation.
- Implementation and modification were guided.
- Conceptual transfer passed; exact project CLI required correction. Git delivery pending.

## 9. Next Step

ROS2 Action: goal, feedback, result and cancellation.

## 10. Transfer Assessment

- Explained why client timeout does not cancel server execution.
- Distinguished business rejection from response timeout.
- Identified duplicate computation risks after timeout.
- Correctly identified client-side timeout configuration.
- Required correction of the exact project parameter and command.

Correct project command:

    ros2 run l3_r1_cpp l3_service_client \
        --ros-args -p response_timeout_ms:=6000

Conceptual transfer: PASS.
Exact project CLI: corrected with guidance.
Independent implementation from scratch: not assessed.

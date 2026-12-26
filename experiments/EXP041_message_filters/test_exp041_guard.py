from test_exp041 import (
    InjectedFault, make, feed, validate, lock_state
)

fs, sync = make()

outputs = []
errors = []
attempts = []


def business(*msgs):
    stamp = validate(msgs)
    attempts.append(stamp)

    if stamp == 200:
        raise InjectedFault("INVALID_DEPTH")

    outputs.append(stamp)


def report_error(exc):
    errors.append(str(exc))


def guarded_callback(*msgs):
    try:
        business(*msgs)
    except InjectedFault as exc:
        report_error(exc)


sync.registerCallback(guarded_callback)

for stamp in (100, 200, 300):
    feed(fs, stamp)

    assert lock_state(sync) == "FREE"
    assert all(not q for q in sync.queues)

    print(
        "STAMP=", stamp,
        "OUTPUTS=", outputs,
        "ERRORS=", errors,
        "LOCK=", lock_state(sync),
        flush=True
    )

assert attempts == [100, 200, 300]
assert outputs == [100, 300]
assert errors == ["INVALID_DEPTH"]

print("EXP041_GUARDED_CALLBACK_PASS")

# Unknown exceptions must not be silently ignored.
fs2, sync2 = make()

def business(*msgs):
    raise RuntimeError("UNEXPECTED_BUG")

sync2.registerCallback(guarded_callback)

try:
    feed(fs2, 400)
except RuntimeError as exc:
    assert str(exc) == "UNEXPECTED_BUG"
    print("EXP041_UNKNOWN_EXCEPTION_PROPAGATION_PASS")
else:
    raise AssertionError("UNKNOWN_EXCEPTION_SWALLOWED")

print("EXP041_ACTIVE_MODIFICATION_PASS")

#!/usr/bin/env bash
# Run from an already built/sourced ROS Jazzy project overlay.
set -Eeo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
EVIDENCE=$(realpath "${1:?provide existing evidence directory}")
test -d "$EVIDENCE"
TMP=$(mktemp -d "$HOME/ai_lab_direction_mutants.XXXXXXXX")
trap 'rm -rf -- "$TMP"' EXIT
PACKAGE="$ROOT/ros2_ws/src/l3_perception_cpp"
python3 - "$PACKAGE" "$TMP" <<'PY'
from pathlib import Path
import shutil, sys
pkg, temp = map(Path, sys.argv[1:])
p = pkg / 'src/coordinate_transformer_cpp.cpp'
s = p.read_text()
guard = '''                // Check the returned transform's direction before applying it.
                if (tf.header.frame_id != "base_link" ||
                    tf.child_frame_id != msg.header.frame_id)
                {
                    reject("TF_PROCESSING_ERROR", "TF_DIRECTION_MISMATCH");
                    publisher_->publish(result);
                    return;
                }

'''
old = '''                    "base_link",
                    msg.header.frame_id,
                    rclcpp::Time(msg.header.stamp)'''
new = '''                    msg.header.frame_id,
                    "base_link",
                    rclcpp::Time(msg.header.stamp)'''
assert s.count(guard) == 1 and s.count(old) == 1
for name, source in [('reverse_guarded', s.replace(old, new, 1)),
                     ('reverse_unguarded', s.replace(guard, '', 1).replace(old, new, 1))]:
    dst = temp / name
    (dst / 'src').mkdir(parents=True)
    for f in ('CMakeLists.txt', 'package.xml', 'src/transform_math.hpp'):
        shutil.copyfile(pkg / f, dst / f)
    (dst / 'src/coordinate_transformer_cpp.cpp').write_text(source)
PY
for variant in reverse_guarded reverse_unguarded; do
  cmake -S "$TMP/$variant" -B "$TMP/$variant/build" -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release > "$EVIDENCE/${variant}_build.log" 2>&1 || { tail -80 "$EVIDENCE/${variant}_build.log"; exit 1; }
  cmake --build "$TMP/$variant/build" -j2 >> "$EVIDENCE/${variant}_build.log" 2>&1 || { tail -80 "$EVIDENCE/${variant}_build.log"; exit 1; }
done
export ROS_DOMAIN_ID=88
python3 -B -u "$ROOT/failure_injection/test_r5_direction_live.py" "$EVIDENCE" \
  "$TMP/reverse_unguarded/build/coordinate_transformer_cpp" \
  "$TMP/reverse_guarded/build/coordinate_transformer_cpp" | tee "$EVIDENCE/t14.log"
grep -Fx T14_ALL_SCENARIOS_PASS "$EVIDENCE/t14.log"

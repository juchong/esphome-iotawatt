"""Exercise the production C++ phase lookup on a host with a C++17 compiler."""

import ast
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


COMPONENT = Path(__file__).resolve().parents[1] / "components" / "iotawatt"


def calibration_tables():
    # Read the constants without importing the ESPHome code generator.
    module = ast.parse((COMPONENT / "sensor.py").read_text(encoding="utf-8"))
    tables = next(
        ast.literal_eval(node.value)
        for node in module.body
        if isinstance(node, ast.Assign)
        and any(getattr(target, "id", None) == "PHASE_TABLES" for target in node.targets)
    )
    for model, config in tables.items():
        for frequency in ("p50", "p60"):
            if frequency in config:
                yield model, frequency, config[frequency]


class PhaseLookupTest(unittest.TestCase):
    def test_calibration_boundaries(self):
        source = (COMPONENT / "iotawatt.cpp").read_text(encoding="utf-8")
        start = source.index("static float lookup_phase(")
        end = source.index("\n}", start) + 2
        checks = []
        singletons = []
        for model, frequency, table in calibration_tables():
            self.assertEqual(len(table) % 2, 1, (model, frequency))
            thresholds = table[1::2]
            self.assertEqual(thresholds, sorted(set(thresholds)), (model, frequency))
            values = ", ".join(f"{float(v)}f" for v in table)
            group = singletons if len(table) == 1 else checks
            group.append(f'  check("{model} {frequency}", {{{values}}});')
        self.assertTrue(checks)

        program = r"""
#include <cmath>
#include <cstddef>
#include <iostream>
#include <vector>
using std::size_t;
""" + source[start:end] + r"""

int failures = 0, boundaries = 0, singles = 0;
void check(const char* model, const std::vector<float>& table) {
  if (table.size() == 1) {
    ++singles;
    if (lookup_phase(table, 1.0f) != table.front()) ++failures;
    return;
  }
  for (size_t i = 1; i < table.size(); i += 2) {
    float t = table[i];
    for (float amps : {std::nextafter(t, -INFINITY), t, std::nextafter(t, INFINITY)}) {
      ++boundaries;
      float expected = amps <= t ? table[i - 1] : table[i + 1];
      float got = lookup_phase(table, amps);
      if (got != expected) {
        ++failures;
        std::cerr << model << " threshold " << t << " A, expected " << expected
                  << " degrees, got " << got << "\n";
      }
    }
  }
}
int main() {
  if (lookup_phase({}, 0.0f) != 0.0f) ++failures;
""" + "\n".join(checks) + r"""
  // Unpatched lookup underflows on a one-element vector. Callers skip these.
  if (failures == 0) {
""" + "\n".join(singletons) + r"""
  }
  std::cout << boundaries << " boundary checks, " << singles
            << " single-value tables, one empty table, " << failures << " failures\n";
  return failures != 0;
}
"""
        with tempfile.TemporaryDirectory() as directory:
            exe = Path(directory) / "phase_test"
            subprocess.run(
                [os.environ.get("CXX", "c++"), "-std=c++17", "-x", "c++", "-", "-o", exe],
                input=program, text=True, check=True,
            )
            subprocess.run([exe], check=True)


if __name__ == "__main__":
    unittest.main()

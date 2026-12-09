from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest


ROOT = Path(__file__).resolve().parents[1]


class JavaObservationRequestV3ProtocolTests(unittest.TestCase):
    def test_standalone_step_v3_is_strictly_decoded_before_executor_effects(self):
        sources = [
            ROOT / "mc2p/backends/runtime_overlays/mc121_actions/ClientActionRequest.java",
            ROOT / "mc2p/backends/runtime_overlays/mc121_observation/ClientObservationRequestV3.java",
            ROOT / "deployment/fabric-observation-probe/src/main/java/com/mc2p/deployment/DeploymentStepV3.java",
            ROOT / "tests/java/DeploymentStepV3Test.java",
        ]
        gson, = (ROOT / ".gradle/caches/modules-2/files-2.1/com.google.code.gson/gson/2.10.1").glob("*/*.jar")
        java = ROOT / ".venv/Library/bin"
        with TemporaryDirectory(prefix="mc2p-deployment-step-v3-") as directory:
            compiled = subprocess.run(
                [str(java / "javac.exe"), "-encoding", "UTF-8", "-cp", str(gson), "-d", directory,
                 *(str(source) for source in sources)], capture_output=True, text=True, errors="replace", timeout=30)
            self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
            tested = subprocess.run(
                [str(java / "java.exe"), "-cp", directory + ";" + str(gson), "DeploymentStepV3Test"],
                capture_output=True, text=True, errors="replace", timeout=30)
            self.assertEqual(tested.returncode, 0, tested.stdout + tested.stderr)
            self.assertIn("DEPLOYMENT_STEP_V3_OK", tested.stdout)

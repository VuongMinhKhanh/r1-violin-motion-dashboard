from __future__ import annotations

from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]


class OneClickLauncherContractTests(unittest.TestCase):
    def read(self, relative: str) -> str:
        path = ROOT / relative
        self.assertTrue(path.is_file(), f"missing app launcher: {relative}")
        return path.read_text(encoding="utf-8")

    def test_double_click_launcher_invokes_hidden_powershell_app(self):
        cmd = self.read("Launch R1 Violin Dashboard.cmd")
        self.assertIn("powershell.exe", cmd)
        self.assertIn("-WindowStyle Hidden", cmd)
        self.assertIn("scripts\\windows\\launch_app.ps1", cmd)
        self.assertIn('-ProjectRoot "%~dp0."', cmd)
        self.assertNotIn("pause", cmd.lower())

    def test_desktop_installer_invokes_shortcut_installer(self):
        cmd = self.read("Install R1 Violin Dashboard App.cmd")
        self.assertIn("scripts\\windows\\install_shortcut.ps1", cmd)
        self.assertIn('-ProjectRoot "%~dp0."', cmd)

    def test_linux_bootstrap_is_idempotent_and_launches_foreground_runtime(self):
        script = self.read("scripts/launch_app.sh")
        self.assertIn("pyproject.toml", script)
        self.assertIn(".install-stamp", script)
        self.assertIn("r1-violin-verify", script)
        self.assertIn("--samples-per-segment 301", script)
        self.assertIn("exec", script)
        self.assertIn("r1-violin-dashboard", script)
        self.assertNotIn("--open-browser", script)
        self.assertNotIn("rt/lowcmd", script)
        self.assertNotIn("rt/arm_sdk", script)

    def test_windows_launcher_handles_wsl_unc_and_waits_for_readiness(self):
        script = self.read("scripts/windows/launch_app.ps1")
        self.assertIn("[switch]$DryRun", script)
        self.assertIn(".ProviderPath", script)
        self.assertIn(r"wsl\.localhost", script)
        self.assertIn(r"wsl\$", script)
        self.assertIn("healthz", script)
        self.assertIn("Start-Process", script)
        self.assertIn("-WindowStyle Hidden", script)
        self.assertIn("scripts/launch_app.sh", script)
        self.assertIn("R1_VIOLIN_PORT=$Port", script)
        self.assertIn("Convert-ProjectPath", script)
        self.assertIn("cd --", script)
        self.assertNotIn("Quote-ProcessArgument", script)

    def test_shortcut_installer_creates_named_desktop_lnk(self):
        script = self.read("scripts/windows/install_shortcut.ps1")
        self.assertIn(".ProviderPath", script)
        self.assertIn("WScript.Shell", script)
        self.assertIn("R1 Violin Dashboard.lnk", script)
        self.assertIn("launch_app.ps1", script)
        self.assertIn("GetFolderPath('Desktop')", script)

    def test_readme_documents_one_click_install_launch_and_logs(self):
        readme = self.read("README.md")
        self.assertIn("Install R1 Violin Dashboard App.cmd", readme)
        self.assertIn("Launch R1 Violin Dashboard.cmd", readme)
        self.assertIn("R1 Violin Dashboard.lnk", readme)
        self.assertIn(r"%LOCALAPPDATA%\R1ViolinDashboard", readme)

    def test_ci_parses_and_contract_tests_launchers_on_windows(self):
        workflow = self.read(".github/workflows/ci.yml")
        self.assertIn("windows-latest", workflow)
        self.assertIn("System.Management.Automation.Language.Parser", workflow)
        self.assertIn("tests.test_launchers", workflow)


if __name__ == "__main__":
    unittest.main()

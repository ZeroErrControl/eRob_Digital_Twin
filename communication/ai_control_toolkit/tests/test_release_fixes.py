"""V2.0 测试包收尾修复的离线回归（入口、自检、网关检查与文档）。系统查询一律 Mock，不连设备、不改设置。"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import netcheck
import selfcheck
import units
import zeroerr
from test_netcheck import FakeHost, MAC_INDEX
from test_selfcheck import FakeNpcapHost, VERSIONS, by_id, machine

SCRIPT = str(ROOT / "scripts" / "zeroerr.py")


def args(gateway=None, ethercat=False, no_connect=True):
    return SimpleNamespace(gateway=gateway, ethercat=ethercat, no_connect=no_connect)


def text(name):
    return (ROOT / name).read_text(encoding="utf-8")


class AsciiJsonTests(unittest.TestCase):
    """cleanroom-3.11/3.14（重要）：终端 JSON 纯 ASCII，中文 Windows 默认代码页 936 下也能解析。"""

    def test_every_entry_prints_ascii_json(self):
        for name, function in (("zeroerr", lambda: zeroerr.emit({"error": "参数错误"})),
                               ("units", lambda: units.main(["--deg", "3"]))):
            with self.subTest(entry=name), contextlib.redirect_stdout(io.StringIO()) as out:
                function()
            out.getvalue().encode("ascii")
            json.loads(out.getvalue())
        with machine("win32", FakeNpcapHost(), files=("System32/wpcap.dll",)), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            selfcheck.main(["--ethercat"])
        out.getvalue().encode("ascii")
        self.assertTrue(json.loads(out.getvalue())["conclusion"])
        with patch.object(netcheck, "current_platform", return_value="win32"), \
                patch.object(netcheck, "_run", side_effect=FakeHost()), \
                contextlib.redirect_stdout(io.StringIO()) as out:
            netcheck.main(["--gateway", "192.168.1.10", "--no-connect"])
        out.getvalue().encode("ascii")
        self.assertTrue(json.loads(out.getvalue())["message"])

    def test_cp936_subprocess_reads_the_chinese_error(self):
        # 复现：默认 locale 为 cp936 的 Python 调用方（不设 PYTHONIOENCODING），按 cp936 解码 stdout。
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONIOENCODING", "PYTHONUTF8")}
        done = subprocess.run([sys.executable, "-B", SCRIPT, "units", "--deg", "3"], cwd=str(ROOT),
                              capture_output=True, env=env, timeout=60)
        payload = json.loads(done.stdout.decode("cp936"))
        self.assertIn("--counts-per-rev", payload["error"])
        self.assertIn("参数错误", payload["error"])


class VirtualenvAndScopeTests(unittest.TestCase):
    """cleanroom/docs-sweep（一般）：自检不把依赖装进系统 Python；只用 EtherCAT 时不要求 CANopen 依赖。"""

    def test_outside_a_venv_the_first_step_is_creating_one(self):
        installed = {k: v for k, v in VERSIONS.items() if k != "canopen"}
        with machine("win32", FakeNpcapHost(), installed=installed), \
                patch.object(selfcheck, "in_virtualenv", return_value=False):
            report = selfcheck.run(args())
        row = by_id(report)["venv"]
        self.assertEqual(row["level"], "fail")
        self.assertEqual(report["next_command"][-3:], ["-m", "venv", str(ROOT / ".venv")])
        install = by_id(report)["dep:canopen"]["command"]
        self.assertEqual(install[0], str(ROOT / ".venv" / "Scripts" / "python.exe"))  # never the global Python
        self.assertEqual(install[-1], str(ROOT / "canopen" / "requirements.txt"))

    def test_outside_a_venv_with_everything_installed_only_warns(self):
        with machine("win32", FakeNpcapHost(), files=("System32/wpcap.dll",)), \
                patch.object(selfcheck, "in_virtualenv", return_value=False):
            report = selfcheck.run(args())
        self.assertEqual(by_id(report)["venv"]["level"], "warn")
        self.assertTrue(report["ok"])

    def test_mac_venv_python_path(self):
        host = FakeNpcapHost(sysctl={"hw.optional.arm64": "1"})
        installed = {k: v for k, v in VERSIONS.items() if k != "canopen"}
        with machine("darwin", host, installed=installed), patch.object(selfcheck, "in_virtualenv", return_value=False):
            report = selfcheck.run(args())
        self.assertEqual(by_id(report)["dep:canopen"]["command"][0], str(ROOT / ".venv" / "bin" / "python"))

    def test_inside_a_venv_nothing_changes(self):
        with machine("win32", FakeNpcapHost(), files=("System32/wpcap.dll",)), \
                patch.object(selfcheck, "in_virtualenv", return_value=True):
            report = selfcheck.run(args())
        self.assertEqual(by_id(report)["venv"]["level"], "ok")
        self.assertEqual(report["verdict"], "ok")

    def test_ethercat_only_machine_passes_without_canopen(self):
        installed = {"pysoem": "1.1.13"}
        with machine("win32", FakeNpcapHost(), installed=installed, files=("System32/wpcap.dll",)):
            report = selfcheck.run(args(ethercat=True))
        rows = by_id(report)
        for dist in ("canopen", "python-can"):
            self.assertNotEqual(rows[f"dep:{dist}"]["level"], "fail")
            self.assertFalse(rows[f"dep:{dist}"]["required"])
        self.assertNotEqual(report["verdict"], "fail")
        self.assertTrue(report["ok"])

    def test_ethercat_only_install_uses_ethercat_requirements(self):
        with machine("win32", FakeNpcapHost(), installed={}, files=("System32/wpcap.dll",)):
            report = selfcheck.run(args(ethercat=True))
        self.assertEqual(by_id(report)["dep:pysoem"]["command"][-1], str(ROOT / "ethercat" / "requirements.txt"))

    def test_gateway_still_needs_canopen(self):
        with machine("win32", FakeNpcapHost(), installed={"pysoem": "1.1.13"}, files=("System32/wpcap.dll",)):
            report = selfcheck.run(args(gateway="169.254.212.10", ethercat=True))
        self.assertEqual(by_id(report)["dep:canopen"]["level"], "fail")


class EthercatOnlySerialTests(unittest.TestCase):
    """release_wf_last-2（一般）：只装 EtherCAT 依赖时 selfcheck --ethercat 不再提醒 pyserial（SLCAN 仅 CANopen 用）。"""

    def test_ethercat_only_does_not_warn_about_pyserial(self):
        with machine("win32", FakeNpcapHost(), installed={"pysoem": "1.1.13"}, files=("System32/wpcap.dll",)):
            report = selfcheck.run(args(ethercat=True))
        row = by_id(report)["dep:pyserial"]
        self.assertEqual(row["level"], "ok")
        self.assertFalse(row["required"])
        self.assertIn("SLCAN", row["detail"])
        self.assertEqual(report["verdict"], "ok")
        self.assertEqual(report["conclusion"], "环境就绪")

    def test_without_ethercat_pyserial_still_warns(self):
        installed = {k: v for k, v in VERSIONS.items() if k != "pyserial"}
        with machine("win32", FakeNpcapHost(), installed=installed, files=("System32/wpcap.dll",)):
            report = selfcheck.run(args())
        row = by_id(report)["dep:pyserial"]
        self.assertEqual(row["level"], "warn")
        self.assertIn("SLCAN", row["advice"])

    def test_gateway_keeps_the_canopen_rule(self):
        with machine("win32", FakeNpcapHost(), installed={"pysoem": "1.1.13"}, files=("System32/wpcap.dll",)):
            report = selfcheck.run(args(gateway="169.254.212.10", ethercat=True))
        self.assertEqual(by_id(report)["dep:pyserial"]["level"], "warn")  # CANopen in scope: unchanged


class DetectPysoemInstallTests(unittest.TestCase):
    """release_wf_last-3（一般）：detect 缺 pysoem 时的安装命令与 selfcheck 一致：不在虚拟环境先建 .venv、
    用 .venv 解释器安装；在虚拟环境用当前解释器。只调用 ethercat_requirements，不运行 detect。"""

    REQUIREMENT = str(ROOT / "ethercat" / "requirements.txt")

    @staticmethod
    def env(platform_name="win32"):
        return {"platform": platform_name, "python_bits": 64, "npcap": "Running", "pcap_api": True,
                "bpf_access": True, "pysoem": False}

    def selfcheck_rows(self, platform_name, venv):
        host = FakeNpcapHost(sysctl={"hw.optional.arm64": "1"})
        with machine(platform_name, host, installed={}, files=("System32/wpcap.dll",), venv=venv, bpf_access=True):
            return by_id(selfcheck.run(args(ethercat=True)))

    def test_outside_a_venv_detect_creates_the_venv_first(self):
        for platform_name, python in (("win32", ROOT / ".venv" / "Scripts" / "python.exe"),
                                      ("darwin", ROOT / ".venv" / "bin" / "python")):
            with self.subTest(platform=platform_name):
                with patch.object(selfcheck, "in_virtualenv", return_value=False):
                    issue = zeroerr.ethercat_requirements(self.env(platform_name))[0]
                self.assertEqual(issue["component"], "pysoem")
                self.assertEqual(issue["command"], [sys.executable, "-m", "venv", str(ROOT / ".venv")])
                self.assertEqual(issue["install_command"],
                                 [str(python), "-m", "pip", "install", "-r", self.REQUIREMENT])
                self.assertIn(".venv", issue["action"])
                rows = self.selfcheck_rows(platform_name, venv=False)
                self.assertEqual(issue["command"], rows["venv"]["command"])
                self.assertEqual(issue["install_command"], rows["dep:pysoem"]["command"])

    def test_inside_a_venv_detect_uses_the_current_interpreter(self):
        with patch.object(selfcheck, "in_virtualenv", return_value=True):
            issue = zeroerr.ethercat_requirements(self.env())[0]
        self.assertEqual(issue["command"], [sys.executable, "-m", "pip", "install", "-r", self.REQUIREMENT])
        self.assertNotIn("install_command", issue)
        self.assertEqual(issue["command"], self.selfcheck_rows("win32", venv=True)["dep:pysoem"]["command"])


class CommandTextTests(unittest.TestCase):
    """cleanroom（一般）：next_command 用绝对脚本路径；Windows 同时给 PowerShell 与 cmd 写法。"""

    def test_tool_command_uses_the_absolute_script(self):
        self.assertEqual(netcheck.tool_command("detect")[1], SCRIPT)
        self.assertEqual(zeroerr.endpoint("canopen", can_id=3)["command_prefix"][1], SCRIPT)

    def test_powershell_form_is_consistent(self):
        plain = netcheck.command_text([r"C:\Python\python.exe", r"C:\pkg\scripts\zeroerr.py", "detect"], "win32")
        spaced = netcheck.command_text([r"C:\客户 目录\python.exe", r"C:\客户 目录\scripts\zeroerr.py", "detect"],
                                       "win32")
        self.assertTrue(plain.startswith("& "))
        self.assertTrue(spaced.startswith('& "C:\\客户 目录\\python.exe"'))

    def test_cmd_form_has_no_call_operator(self):
        line = netcheck.command_text_cmd([r"C:\客户 目录\python.exe", r"C:\客户 目录\scripts\zeroerr.py", "detect"])
        self.assertFalse(line.startswith("&"))
        self.assertEqual(line, r'"C:\客户 目录\python.exe" "C:\客户 目录\scripts\zeroerr.py" detect')

    def test_reports_carry_the_cmd_form_on_windows_only(self):
        with machine("win32", FakeNpcapHost(), files=("System32/wpcap.dll",)):
            report = selfcheck.run(args())
        self.assertEqual(report["next_command_text_cmd"], netcheck.command_text_cmd(report["next_command"]))
        self.assertTrue(report["next_command_text"].startswith("& "))
        with patch.object(netcheck, "current_platform", return_value="win32"), \
                patch.object(netcheck, "_run", side_effect=FakeHost()):
            check = netcheck.check("192.168.1.10", connect=False)
        self.assertIn("next_command_text_cmd", check)
        host = FakeNpcapHost(sysctl={"hw.optional.arm64": "1"})
        with machine("darwin", host):
            self.assertNotIn("next_command_text_cmd", selfcheck.run(args()))


class MacGuideAndBpfTests(unittest.TestCase):
    """docs-sweep：雷电口 UP 时 setup_guide 仍填实际连通的网口；BPF 修复命令与 sudo connect 衔接。"""

    def test_setup_guide_picks_the_linked_port(self):
        interfaces = [
            {"name": "Thunderbolt 1", "device": "en1", "kind": "wired", "enabled": True, "link_up": False,
             "addresses": []},
            {"name": "Ethernet Adapter", "device": "en4", "kind": "wired", "enabled": True, "link_up": False,
             "addresses": []},
            {"name": "USB 10/100/1000 LAN", "device": "en5", "kind": "wired", "enabled": True, "link_up": True,
             "addresses": [{"address": "169.254.33.12", "prefix": 16, "state": "", "usable": True}]},
        ]
        with patch.object(netcheck, "current_platform", return_value="darwin"):
            guide = netcheck.setup_guide(netcheck.ipaddress.IPv4Address("192.168.1.10"), 4001,
                                         "no_matching_address", interfaces)
        commands = " ".join(c["command"] for c in guide["macos"]["commands"])
        self.assertIn("sudo ifconfig en5 alias", commands)
        self.assertIn("USB 10/100/1000 LAN", " ".join(guide["macos"]["steps"]))

    def test_bpf_fix_runs_detect_with_sudo_and_names_connect(self):
        host = FakeNpcapHost(sysctl={"hw.optional.arm64": "1"})
        with machine("darwin", host, bpf_access=False):
            row = by_id(selfcheck.run(args(ethercat=True)))["bpf"]
        self.assertEqual(row["command"][:3], ["sudo", row["command"][1], SCRIPT])
        self.assertIn("connect", row["advice"])
        needs = zeroerr.ethercat_requirements({"platform": "darwin", "python_bits": 64, "pysoem": True,
                                               "bpf_access": False})
        self.assertEqual(needs[0]["command"][2], SCRIPT)
        self.assertIn("connect", needs[0]["action"])

    def test_detect_under_sudo_keeps_sudo_for_connect(self):
        env = {"platform": "darwin", "python_bits": 64, "pysoem": True, "bpf_access": True,
               "running_as_root": True, "wired": [{"InterfaceGuid": "en5"}]}
        probes = [{"ok": True, "interface": "en5", "slaves": [{"slave": 1, "name": "ZeroErr"}]}]
        result = zeroerr.classify(env, {}, probes)
        self.assertEqual(result["next_command"][0], "sudo")
        self.assertEqual(result["next_command"][-1], "connect")
        env["running_as_root"] = False
        self.assertNotEqual(zeroerr.classify(env, {}, probes)["next_command"][0], "sudo")


class EntryTests(unittest.TestCase):
    def test_protocol_help_names_the_public_entry(self):
        with patch.object(zeroerr.subprocess, "call", return_value=0) as call:
            zeroerr.main(["ethercat", "--help"])
        self.assertEqual(call.call_args.kwargs["env"]["ZEROERR_PROG"], "zeroerr.py ethercat")
        with patch.object(zeroerr.subprocess, "call", return_value=0) as call:
            zeroerr.main(["canopen", "--help"])
        self.assertEqual(call.call_args.kwargs["env"]["ZEROERR_PROG"], "zeroerr.py canopen")


class DocumentTests(unittest.TestCase):
    """docs-sweep / cleanroom：文档与版本口径。"""

    # Intentional diagnostic version change; no motion/protocol assertion is relaxed.
    STATUS = "V2.1.0"

    def test_version_and_status_are_one(self):
        self.assertEqual(text("VERSION").split(), [self.STATUS, "2026-11-09"])
        for name in ("README.md", "README_zh.md", "SKILL.md", "SKILL_zh.md",
                     "references/macos.md", "references/gcan212.md", "SOURCES.md"):
            with self.subTest(name=name):
                body = text(name)
                self.assertNotIn("暂定", body)
                self.assertNotIn("provisional", body)
        self.assertIn(self.STATUS, text("README.md"))
        self.assertIn(self.STATUS, text("SKILL.md"))
        for name in ("README_zh.md", "SKILL_zh.md"):
            self.assertIn("（2026-11-04）", text(name))
            self.assertIn("DIAGNOSTIC_zh.md", text(name))
        self.assertIn("回程根因尚未确定", text("README_zh.md"))
        changelog = text("CHANGELOG_zh.md")
        self.assertIn("V2.0", changelog)
        self.assertIn("已知限制", changelog)

    def test_skill_frontmatter_is_valid(self):
        body = text("SKILL.md")
        match = re.match(r"^---\n(.*?)\n---\n", body, re.S)
        self.assertIsNotNone(match)
        fields = dict(line.split(":", 1) for line in match[1].splitlines())
        self.assertEqual(fields["name"].strip(), "zeroerr-public-protocol-control")
        self.assertTrue(fields["description"].strip())
        self.assertLessEqual(len(fields["description"].strip()), 1024)

    def test_skill_first_use_covers_install_encoding_and_connect(self):
        body_en = text("SKILL.md")
        body_zh = text("SKILL_zh.md")
        for token in (".venv", "requirements", "ConvertFrom-Json", "connect", "stop.halt_sent",
                      "next_command_text_cmd", "final_error_count"):
            with self.subTest(token=token):
                self.assertIn(token, body_en)
        self.assertIn("新上电", body_zh)

    def test_readme_section6_output_files_are_unique(self):
        body = text("README_zh.md")
        if "## 6." not in body or "## 7." not in body:
            return
        section = body[body.index("## 6."):body.index("## 7.")]
        paths = re.findall(r"--(?:output|record-output) (\S+)", section)
        duplicated = sorted({p for p in paths if paths.count(p) > 1})
        self.assertEqual(duplicated, [])

    def test_readme_notes_test_time_and_mac_python3(self):
        self.assertIn("约 3 分钟", text("README_zh.md"))
        self.assertIn("Transfer aborted", text("README.md"))
        self.assertIn("python3 -m venv .venv", text("README.md"))

    def test_units_reference_has_no_unshipped_text_sources(self):
        self.assertNotIn("can_adapter_options_20261017", text("references/units.md"))


if __name__ == "__main__":
    unittest.main()

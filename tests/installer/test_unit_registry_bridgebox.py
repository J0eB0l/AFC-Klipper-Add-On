from pathlib import Path
from typing import List, Sequence

import pytest

from installer.platform_core.console import NC, RED
from installer.platform_core.context import Context
from installer.platform_core.errors import InstallerExit
from installer.unit_registry.extruders import apply_unit_extruder
from installer.unit_registry.registry import (
    additional_buffer_supported,
    additional_default_name,
    unit_for,
)
from installer.unit_registry.selection import UnitSelection
from installer.unit_registry.units import bridgebox
from installer.unit_registry.units.bridgebox import (
    BridgeBox,
    ConnectionOption,
    PoolOption,
    SerialOption,
    SwitchOption,
    connection_label,
    list_bridgebox_ports,
)
from tests.installer.fakes import PrinterTree, RecordingConsole, ScriptedPrompter
from tests.installer.unit_rows import additional_rows, install_rows

BRIDGEBOX = "BridgeBox"
TEMPLATE = "AFC_BridgeBox_1.cfg"


def make_ctx(tree: PrinterTree) -> Context:
    return Context.create(tree.afc_path, home=tree.home)


def install(tree: PrinterTree, sel: UnitSelection, additional: bool = False,
            answers: Sequence[str] = ()) -> Context:
    ctx = make_ctx(tree)
    ctx.afc_config_dir.mkdir(parents=True, exist_ok=True)
    action = BridgeBox().install_additional if additional else BridgeBox().copy_files
    action(ctx, RecordingConsole(), ScriptedPrompter(answers), sel)
    return ctx


def files(ctx: Context) -> List[str]:
    return sorted(p.name for p in ctx.afc_config_dir.iterdir() if p.is_file())


def settings(ctx: Context, name: str = TEMPLATE) -> List[str]:
    """The uncommented ``key: value`` lines of a chain file, without their comments."""
    out = []
    for line in (ctx.afc_config_dir / name).read_text().splitlines():
        if (line
            and not line.startswith(("#", "["))
            and ":" in line):
            out.append(line.split("#")[0].rstrip())
    return out


def selection(**kwargs: object) -> UnitSelection:
    return UnitSelection(installation_type=BRIDGEBOX, **kwargs)  # type: ignore[arg-type]


def activate(option, tree: PrinterTree, sel: UnitSelection, answers: Sequence[str]):  # type: ignore
    console, prompter = RecordingConsole(), ScriptedPrompter(answers)
    message = option.activate(make_ctx(tree), console, prompter, sel)
    return message, console, prompter


class TestFirstInstall:
    def test_copies_the_hardware_and_chain_files(self, printer_tree: PrinterTree) -> None:
        ctx = install(printer_tree, selection())
        assert files(ctx) == [TEMPLATE, "AFC_Hardware.cfg"]
        source = printer_tree.afc_path / "templates" / "AFC_Hardware-AFC.cfg"
        assert (ctx.afc_config_dir / "AFC_Hardware.cfg").read_bytes() == source.read_bytes()

    def test_the_defaults_leave_the_file_as_the_template(
        self, printer_tree: PrinterTree
    ) -> None:
        ctx = install(printer_tree, selection())
        lines = settings(ctx)
        assert not any(line.startswith("buffer_type:") for line in lines), "bambu is the default"
        assert "pool_ams: 4" in lines
        assert "pool_ht: 8" in lines
        assert "serial_port: auto" in lines
        assert "extruder: extruder" in lines
        assert "connection: wifi" not in lines
        template = (printer_tree.afc_path / "templates" / TEMPLATE).read_text()
        assert (ctx.afc_config_dir / TEMPLATE).read_text() == template

    def test_the_counts_and_the_port_are_written(self, printer_tree: PrinterTree) -> None:
        port = "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_AA-if00"
        sel = selection(
            bridgebox_pool_ams=2, bridgebox_pool_ht=0, bridgebox_serial=port, extruder="extruder1",
        )
        # The extruder line stays the template's: the installer's extruder step writes it.
        assert settings(install(printer_tree, sel)) == [
            f"serial_port: {port}",
            "extruder: extruder",
            "pool_ams: 2",
            "pool_ht: 0",
            "ams_names: Bambu_AMS_1, Bambu_AMS_2, Bambu_AMS_3, Bambu_AMS_4",
            "ht_names: Bambu_AMS_HT_1, Bambu_AMS_HT_2, Bambu_AMS_HT_3, Bambu_AMS_HT_4, "
            "Bambu_AMS_HT_5, Bambu_AMS_HT_6, Bambu_AMS_HT_7, Bambu_AMS_HT_8",
            "auto_drop: True",
        ]

    def test_usb_then_wifi_turns_the_connection_line_on(self, printer_tree: PrinterTree) -> None:
        lines = settings(install(printer_tree, selection(bridgebox_connection="usb_wifi")))
        assert "connection: wifi" in lines
        assert "serial_port: auto" in lines

    def test_wifi_only_points_serial_port_at_the_address_with_the_default_port(
        self, printer_tree: PrinterTree
    ) -> None:
        sel = selection(bridgebox_connection="wifi", bridgebox_address="192.168.1.50")
        lines = settings(install(printer_tree, sel))
        assert "serial_port: tcp://192.168.1.50:8888" in lines
        assert "serial_port: auto" not in lines
        assert "connection: wifi" not in lines

    def test_wifi_only_keeps_a_port_the_user_gave(self, printer_tree: PrinterTree) -> None:
        sel = selection(bridgebox_connection="wifi", bridgebox_address="bridge.local:9000")
        assert "serial_port: tcp://bridge.local:9000" in settings(install(printer_tree, sel))

    def test_a_filament_switch_turns_the_pool_switch_line_on(
        self, printer_tree: PrinterTree
    ) -> None:
        lines = settings(install(printer_tree, selection(bridgebox_switch=True)))
        assert "pool_switch: 1" in lines

    def test_no_filament_switch_leaves_the_pool_switch_line_commented(
        self, printer_tree: PrinterTree
    ) -> None:
        assert "pool_switch: 1" not in settings(install(printer_tree, selection()))

    def test_a_file_without_a_final_newline_gets_one(self, printer_tree: PrinterTree) -> None:
        template = printer_tree.afc_path / "templates" / TEMPLATE
        template.write_text(template.read_text().rstrip("\n") + "\npool_ht: 8")
        ctx = install(printer_tree, selection(bridgebox_pool_ht=3))
        text = (ctx.afc_config_dir / TEMPLATE).read_text()
        assert text.endswith("\npool_ht: 3\n")


class TestAdditionalChain:
    def test_copies_the_template_under_the_chain_name_and_renames_the_section(
        self, printer_tree: PrinterTree
    ) -> None:
        sel = selection(unit_name="Chain_2", is_additional_unit=True, bridgebox_pool_ams=1)
        ctx = install(printer_tree, sel, additional=True)
        assert files(ctx) == ["AFC_BridgeBox_2.cfg"]
        text = (ctx.afc_config_dir / "AFC_BridgeBox_2.cfg").read_text()
        assert "\n[AFC_BridgeBox Chain_2]\n" in text
        assert "\n[AFC_BridgeBox Chain_1]\n" not in text
        assert "# [AFC_BridgeBox Chain_1] below" in text, "comments are left alone"
        lines = settings(ctx, "AFC_BridgeBox_2.cfg")
        assert "pool_ams: 1" in lines

    def test_the_first_chains_unit_names_are_commented_out(
        self, printer_tree: PrinterTree
    ) -> None:
        sel = selection(unit_name="Chain_2", is_additional_unit=True)
        ctx = install(printer_tree, sel, additional=True)
        text = (ctx.afc_config_dir / "AFC_BridgeBox_2.cfg").read_text()
        template = (printer_tree.afc_path / "templates" / TEMPLATE).read_text()
        for key in ("ams_names", "ht_names"):
            original = [line for line in template.splitlines() if line.startswith(f"{key}:")]
            assert original, key
            assert f"#{original[0]}\n" in text
            assert f"\n{original[0]}\n" not in text


@pytest.mark.parametrize("additional, name", [(False, TEMPLATE), (True, "AFC_BridgeBox_2.cfg")],
                         ids=["copy_files", "install_additional"])
class TestAnExistingChainFile:
    OLD = "[AFC_BridgeBox Chain_1]\npool_ams: 3\npool_ht: 1\nams_names: Left\n"

    def _install(self, tree: PrinterTree, additional: bool, name: str, answer: str) -> str:
        """
        :param tree: the printer's files
        :param additional: install a further chain instead of the first
        :param name: the chain file that is already there
        :param answer: what the user answers about it
        :return str: the chain file afterwards
        """
        path = make_ctx(tree).afc_config_dir / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(self.OLD)
        install(tree, selection(unit_name="Chain_2", bridgebox_pool_ams=2, bridgebox_pool_ht=0),
                additional, [answer])
        return path.read_text()

    def test_a_skipped_file_stays_as_it_is(self, printer_tree: PrinterTree, additional: bool,
                                           name: str) -> None:
        assert self._install(printer_tree, additional, name, "s") == self.OLD

    def test_an_overwritten_file_gets_the_choices(self, printer_tree: PrinterTree,
                                                  additional: bool, name: str) -> None:
        lines = self._install(printer_tree, additional, name, "o").splitlines()
        assert "pool_ams: 2" in lines
        assert "pool_ht: 0" in lines


class TestAdditionalBufferSupported:
    def test_the_chain_builds_its_own_buffer(self) -> None:
        assert additional_buffer_supported(BRIDGEBOX) is False


class TestExtruderChoice:
    def test_the_first_chain_is_targeted_in_its_own_file(self, printer_tree: PrinterTree) -> None:
        ctx = make_ctx(printer_tree)
        target = BridgeBox().buffer_target(ctx, selection(unit_name="ignored"))
        assert target == (
            "Chain_1", "AFC_BridgeBox", ctx.afc_config_dir / TEMPLATE, "Chain_1", ""
        )

    def test_an_additional_chain_is_targeted_by_its_name(self, printer_tree: PrinterTree) -> None:
        ctx = make_ctx(printer_tree)
        sel = selection(unit_name="Chain_2", is_additional_unit=True)
        target = BridgeBox().buffer_target(ctx, sel)
        assert target == (
            "Chain_2", "AFC_BridgeBox", ctx.afc_config_dir / "AFC_BridgeBox_2.cfg", "Chain_2", ""
        )

    def test_the_chosen_extruder_is_written_into_the_chain(
        self, printer_tree: PrinterTree
    ) -> None:
        sel = selection(unit_name="Chain_2", is_additional_unit=True, extruder="extruder1")
        ctx = install(printer_tree, sel, additional=True)
        (ctx.afc_config_dir / "AFC_Hardware.cfg").write_text(
            "[AFC_extruder Tool1]\nextruder_name: extruder1\n"
        )
        apply_unit_extruder(ctx, RecordingConsole(), ScriptedPrompter([]), sel)
        lines = settings(ctx, "AFC_BridgeBox_2.cfg")
        assert "extruder: Tool1" in lines
        assert "extruder: extruder" not in lines


class TestChainNames:
    def write(self, ctx: Context, name: str, text: str = "placeholder\n") -> None:
        ctx.afc_config_dir.mkdir(parents=True, exist_ok=True)
        (ctx.afc_config_dir / name).write_text(text)

    def test_chain_1_when_no_chain_exists(self, printer_tree: PrinterTree) -> None:
        ctx = make_ctx(printer_tree)
        self.write(ctx, "AFC_Turtle_1.cfg")
        assert additional_default_name(ctx, selection()) == "Chain_1"

    def test_the_first_chains_file_takes_chain_1(self, printer_tree: PrinterTree) -> None:
        ctx = make_ctx(printer_tree)
        self.write(ctx, TEMPLATE)
        assert additional_default_name(ctx, selection()) == "Chain_2"

    def test_the_next_free_chain_file_is_offered(self, printer_tree: PrinterTree) -> None:
        ctx = make_ctx(printer_tree)
        self.write(ctx, TEMPLATE)
        self.write(ctx, "AFC_BridgeBox_2.cfg")
        assert additional_default_name(ctx, selection()) == "Chain_3"

    def test_a_chain_section_in_any_file_takes_its_name(self, printer_tree: PrinterTree) -> None:
        ctx = make_ctx(printer_tree)
        # An older install's file names: AFC_BridgeBox.cfg, AFC_Chain_<N>.cfg.
        self.write(ctx, "AFC_Chain_1.cfg", "[AFC_BridgeBox Chain_1]\nserial_port: auto\n")
        assert additional_default_name(ctx, selection()) == "Chain_2"

    def test_sections_and_files_both_count(self, printer_tree: PrinterTree) -> None:
        ctx = make_ctx(printer_tree)
        self.write(ctx, TEMPLATE)
        self.write(ctx, "AFC_other.cfg", "[AFC_BridgeBox Chain_2 ]\n")
        assert additional_default_name(ctx, selection()) == "Chain_3"

    def test_commented_sections_and_backups_do_not_count(self, printer_tree: PrinterTree) -> None:
        ctx = make_ctx(printer_tree)
        self.write(ctx, "AFC_x.cfg", "#[AFC_BridgeBox Chain_1]\n# [AFC_BridgeBox Chain_1] below\n")
        self.write(ctx, "AFC_Chain_1.cfg.bak", "[AFC_BridgeBox Chain_1]\n")
        assert additional_default_name(ctx, selection()) == "Chain_1"

    def test_chain_files_are_numbered_after_the_chain(self) -> None:
        assert bridgebox.chain_file("Chain_1") == "AFC_BridgeBox_1.cfg"
        assert bridgebox.chain_file("Chain_12") == "AFC_BridgeBox_12.cfg"
        assert bridgebox.chain_file("Garage") == "AFC_BridgeBox_Garage.cfg"

    def test_installed_chains_skips_what_it_cannot_read(self, printer_tree: PrinterTree) -> None:
        ctx = make_ctx(printer_tree)
        self.write(ctx, "AFC_y.cfg", "[AFC_BridgeBox Chain_4]\n[AFC_BridgeBox Bambu_AMS_1]\n")
        (ctx.afc_config_dir / "folder.cfg").mkdir()
        assert bridgebox.installed_chains(ctx) == {"Chain_4", "Bambu_AMS_1"}

    def test_the_additional_screen_offers_that_name(self, printer_tree: PrinterTree) -> None:
        unit = unit_for(BRIDGEBOX)
        assert unit is not None
        ctx = make_ctx(printer_tree)
        self.write(ctx, TEMPLATE)
        sel = selection(unit_name="stale")
        assert additional_rows(unit, ctx, sel)[0] == "BridgeBox Chain Name : Chain_2"

    def test_the_first_chain_is_always_chain1(self) -> None:
        assert BridgeBox().default_name == "Chain_1"


class TestMessageAndRows:
    def test_there_is_no_extra_message(self, printer_tree: PrinterTree) -> None:
        assert BridgeBox().message(make_ctx(printer_tree), selection()) == ""

    def test_install_rows_show_every_choice(self) -> None:
        unit = unit_for(BRIDGEBOX)
        assert unit is not None
        sel = selection(bridgebox_connection="wifi", bridgebox_address="10.0.0.9")
        assert install_rows(unit, sel) == [
            "Units on this chain : 4 AMS, 8 AMS HT",
            "Connection : WiFi at 10.0.0.9",
            "USB serial port : none (WiFi only)",
            "Filament switch : No",
        ]


class TestConnectionLabel:
    @pytest.mark.parametrize(
        "connection, address, label",
        [("usb", "", "USB"), ("usb_wifi", "", "USB, then WiFi"), ("wifi", "a.b", "WiFi at a.b")],
    )
    def test_connection_labels(self, connection: str, address: str, label: str) -> None:
        sel = selection(bridgebox_connection=connection, bridgebox_address=address)
        assert connection_label(sel) == label

    def test_selecting_a_bridgebox_fixes_the_buffer(self) -> None:
        sel = UnitSelection(buffer_type="TurtleNeck")
        BridgeBox().on_select(sel)
        assert sel.buffer_type == "Bambu"


class TestPoolOption:
    def test_both_counts_are_asked_and_stored(self, printer_tree: PrinterTree) -> None:
        sel = selection()
        message, console, prompter = activate(PoolOption(), printer_tree, sel, ["2", "1"])
        assert message == "Units on this chain: 2 AMS, 1 AMS HT"
        assert (sel.bridgebox_pool_ams, sel.bridgebox_pool_ht) == (2, 1)
        assert prompter.prompts == [
            "How many AMS or AMS 2 Pro units on this chain? (0-4, Enter keeps 4): ",
            "How many AMS HT units on this chain? (0-8, Enter keeps 8): ",
        ]
        assert console.messages[0][0] == "OTHER"

    def test_enter_keeps_a_count(self, printer_tree: PrinterTree) -> None:
        sel = selection(bridgebox_pool_ams=3, bridgebox_pool_ht=2)
        message, _, _ = activate(PoolOption(), printer_tree, sel, ["", " 0 "])
        assert message == "Units on this chain: 3 AMS, 0 AMS HT"
        assert (sel.bridgebox_pool_ams, sel.bridgebox_pool_ht) == (3, 0)

    @pytest.mark.parametrize("answers", [["5", "1"], ["1", "9"], ["x", "1"], ["1", "-1"],
                                         ["10", "1"]])
    def test_out_of_range_counts_are_refused_together(
        self, printer_tree: PrinterTree, answers: List[str]
    ) -> None:
        sel = selection()
        message, _, _ = activate(PoolOption(), printer_tree, sel, answers)
        assert message == f"{RED}Enter 0 to 4 AMS units and 0 to 8 AMS HT units.{NC}"
        assert (sel.bridgebox_pool_ams, sel.bridgebox_pool_ht) == (4, 8)

    def test_an_empty_chain_is_refused(self, printer_tree: PrinterTree) -> None:
        sel = selection()
        message, _, _ = activate(PoolOption(), printer_tree, sel, ["0", "0"])
        assert message == f"{RED}A chain needs at least one AMS or AMS HT.{NC}"
        assert (sel.bridgebox_pool_ams, sel.bridgebox_pool_ht) == (4, 8)

    def test_end_of_input_stops_the_installer(self, printer_tree: PrinterTree) -> None:
        with pytest.raises(InstallerExit) as info:
            activate(PoolOption(), printer_tree, selection(), ["1"])
        assert info.value.code == 1

    def test_value_shows_both_counts(self) -> None:
        assert PoolOption().value(selection(bridgebox_pool_ht=0)) == "4 AMS, 0 AMS HT"


class TestConnectionOption:
    def test_the_three_ways_are_explained_before_the_prompt(
        self, printer_tree: PrinterTree
    ) -> None:
        sel = selection()
        message, console, prompter = activate(ConnectionOption(), printer_tree, sel, ["1"])
        assert [kind for kind, _ in console.messages] == ["OTHER"] * 3
        assert [text[:2] for _, text in console.messages] == ["1.", "2.", "3."]
        assert prompter.prompts == [
            "How does Klipper reach this BridgeBox? (1-3, Enter keeps USB): "
        ]
        assert (message, sel.bridgebox_connection) == ("Connection: USB", "usb")

    def test_two_is_usb_then_wifi(self, printer_tree: PrinterTree) -> None:
        sel = selection()
        message, _, _ = activate(ConnectionOption(), printer_tree, sel, ["2"])
        assert (message, sel.bridgebox_connection) == ("Connection: USB, then WiFi", "usb_wifi")

    def test_three_asks_for_the_address(self, printer_tree: PrinterTree) -> None:
        sel = selection()
        message, _, prompter = activate(ConnectionOption(), printer_tree, sel,
                                        ["3", "192.168.1.50"])
        assert prompter.prompts[1] == (
            "The address the BridgeBox's setup page showed (for example 192.168.1.50): "
        )
        assert message == "Connection: WiFi at 192.168.1.50"
        assert (sel.bridgebox_connection, sel.bridgebox_address) == ("wifi", "192.168.1.50")

    @pytest.mark.parametrize("typed, address", [
        ("tcp://192.168.1.50:8888", "192.168.1.50:8888"),
        ("serial_port: tcp://192.168.1.50:8888", "192.168.1.50:8888"),
        ("serial_port:tcp://192.168.1.50", "192.168.1.50"),
        ("TCP://bridge.local", "bridge.local"),
    ])
    def test_three_takes_the_address_as_the_page_writes_it(
        self, printer_tree: PrinterTree, typed: str, address: str
    ) -> None:
        sel = selection()
        message, _, _ = activate(ConnectionOption(), printer_tree, sel, ["3", typed])
        assert message == f"Connection: WiFi at {address}"
        assert (sel.bridgebox_connection, sel.bridgebox_address) == ("wifi", address)

    def test_wifi_only_says_what_a_bridgebox_from_another_printer_needs(
        self, printer_tree: PrinterTree
    ) -> None:
        _, console, _ = activate(ConnectionOption(), printer_tree, selection(), ["1"])
        assert console.messages[2] == (
            "OTHER",
            "3. WiFi only: join the bb-bridge hotspot from a phone, choose your network, and "
            "note the address the page shows. A BridgeBox that another printer set up keeps "
            "that printer's link key: plug it into this printer's USB once and Klipper gives "
            "it this printer's key, or run AFC_BRIDGEBOX_RESET_WIFI on that printer first.",
        )

    @pytest.mark.parametrize("address", ["", "192.168.1.50 extra", "http://x", "a:b"])
    def test_a_bad_address_changes_nothing(self, printer_tree: PrinterTree, address: str) -> None:
        sel = selection()
        message, _, _ = activate(ConnectionOption(), printer_tree, sel, ["3", address])
        assert message == (
            f"{RED}Enter the address the way the setup page shows it, like 192.168.1.50.{NC}"
        )
        assert (sel.bridgebox_connection, sel.bridgebox_address) == ("usb", "")

    def test_enter_keeps_the_connection(self, printer_tree: PrinterTree) -> None:
        sel = selection(bridgebox_connection="usb_wifi")
        message, _, _ = activate(ConnectionOption(), printer_tree, sel, [""])
        assert (message, sel.bridgebox_connection) == ("Connection: USB, then WiFi", "usb_wifi")

    @pytest.mark.parametrize("answer", ["4", "0", "usb", "1 2"])
    def test_anything_else_is_refused(self, printer_tree: PrinterTree, answer: str) -> None:
        sel = selection()
        message, _, _ = activate(ConnectionOption(), printer_tree, sel, [answer])
        assert message == f"{RED}Enter 1, 2 or 3.{NC}"
        assert sel.bridgebox_connection == "usb"

    def test_value_is_the_label(self) -> None:
        assert ConnectionOption().value(selection(bridgebox_connection="usb_wifi")) == (
            "USB, then WiFi"
        )


@pytest.fixture
def ports(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> List[str]:
    """Two BridgeBox-like ports and one that is not, under a fake /dev/serial/by-id."""
    by_id = tmp_path / "by-id"
    by_id.mkdir()
    names = [
        "usb-Raspberry_Pi_Pico_E66-if00",
        "usb-Espressif_USB_JTAG_serial_debug_unit_D9:94:9C-if00",
        "usb-Klipper_stm32_1234-if00",
    ]
    for name in names:
        (by_id / name).write_text("")
    monkeypatch.setattr(bridgebox, "SERIAL_BY_ID", by_id)
    return [str(by_id / names[1]), str(by_id / names[0])]


class TestSerialOption:
    def test_lists_the_bridgebox_ports_sorted_and_skips_other_boards(self,
                                                                     ports: List[str]) -> None:
        assert list_bridgebox_ports() == ports

    def test_no_directory_means_no_ports(self, tmp_path: Path,
                                         monkeypatch: pytest.MonkeyPatch) -> None:
        monkeypatch.setattr(bridgebox, "SERIAL_BY_ID", tmp_path / "missing")
        assert list_bridgebox_ports() == []

    def test_the_list_is_shown_with_auto_first(
        self, printer_tree: PrinterTree, ports: List[str]
    ) -> None:
        sel = selection()
        message, console, prompter = activate(SerialOption(), printer_tree, sel, ["2"])
        assert [text for _, text in console.messages] == [
            "A. auto: Klipper finds the BridgeBox on USB by itself.",
            f"1. {ports[0]}",
            f"2. {ports[1]}",
        ]
        assert prompter.prompts == [
            "USB serial port for this BridgeBox (A, a number, or a /dev/serial/by-id path; "
            "Enter keeps auto): "
        ]
        assert (message, sel.bridgebox_serial) == (f"USB serial port: {ports[1]}", ports[1])

    @pytest.mark.parametrize("answer", ["A", "a"])
    def test_a_is_auto(self, printer_tree: PrinterTree, ports: List[str], answer: str) -> None:
        sel = selection(bridgebox_serial=ports[0])
        message, _, _ = activate(SerialOption(), printer_tree, sel, [answer])
        assert (message, sel.bridgebox_serial) == ("USB serial port: auto", "auto")

    def test_a_dev_path_is_taken_as_typed(self, printer_tree: PrinterTree,
                                          ports: List[str]) -> None:
        sel = selection()
        path = "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_AA:BB-if00"
        message, _, _ = activate(SerialOption(), printer_tree, sel, [f" {path} "])
        assert (message, sel.bridgebox_serial) == (f"USB serial port: {path}", path)

    def test_enter_keeps_the_port(self, printer_tree: PrinterTree, ports: List[str]) -> None:
        sel = selection(bridgebox_serial=ports[0])
        message, _, _ = activate(SerialOption(), printer_tree, sel, [""])
        assert (message, sel.bridgebox_serial) == (f"USB serial port: {ports[0]}", ports[0])

    @pytest.mark.parametrize("answer", ["0", "3", "x", "dev/ttyACM0", "/dev/tty ACM0"])
    def test_anything_else_is_refused(
        self, printer_tree: PrinterTree, ports: List[str], answer: str
    ) -> None:
        sel = selection()
        message, _, _ = activate(SerialOption(), printer_tree, sel, [answer])
        assert message == f"{RED}Enter A, a number from the list, or a /dev/serial/by-id path.{NC}"
        assert sel.bridgebox_serial == "auto"

    def test_a_wifi_only_chain_has_no_port_to_pick(self, printer_tree: PrinterTree) -> None:
        sel = selection(bridgebox_connection="wifi", bridgebox_address="10.0.0.9")
        message, console, prompter = activate(SerialOption(), printer_tree, sel, ["1"])
        assert message == "A WiFi only BridgeBox has no USB serial port"
        assert (console.messages, prompter.prompts) == ([], [])
        assert SerialOption().value(sel) == "none (WiFi only)"


class TestSerialOptionValue:
    def test_value_is_the_port_otherwise(self) -> None:
        assert SerialOption().value(selection(bridgebox_serial="/dev/x")) == "/dev/x"


class TestListBridgeboxPorts:
    def test_lists_the_bridgebox_ports_sorted_and_skips_other_boards(self,
                                                                     ports: List[str]) -> None:
        assert list_bridgebox_ports() == ports

    def test_no_directory_means_no_ports(self, tmp_path: Path,
                                         monkeypatch: pytest.MonkeyPatch) -> None:
        monkeypatch.setattr(bridgebox, "SERIAL_BY_ID", tmp_path / "missing")
        assert list_bridgebox_ports() == []


class TestSwitchOptionActivate:
    def test_the_note_is_shown_before_the_prompt(self, printer_tree: PrinterTree) -> None:
        sel = selection()
        message, console, prompter = activate(SwitchOption(), printer_tree, sel, ["y"])
        assert [text for _, text in console.messages] == [
            "A filament switch on this chain's bus is set up from a prompt as soon as it "
            "answers, and can be plugged in or taken out later, with no restart."
        ]
        assert prompter.prompts == [
            "Will this chain have a filament switch? (y/n, Enter keeps No): "
        ]
        assert (message, sel.bridgebox_switch) == ("Filament switch: Yes", True)

    @pytest.mark.parametrize("answer", ["Y", "yes"])
    def test_yes(self, printer_tree: PrinterTree, answer: str) -> None:
        sel = selection()
        activate(SwitchOption(), printer_tree, sel, [answer])
        assert sel.bridgebox_switch is True

    @pytest.mark.parametrize("answer", ["n", "NO"])
    def test_no(self, printer_tree: PrinterTree, answer: str) -> None:
        sel = selection(bridgebox_switch=True)
        message, _, _ = activate(SwitchOption(), printer_tree, sel, [answer])
        assert (message, sel.bridgebox_switch) == ("Filament switch: No", False)

    def test_enter_keeps_the_answer(self, printer_tree: PrinterTree) -> None:
        sel = selection(bridgebox_switch=True)
        message, _, prompter = activate(SwitchOption(), printer_tree, sel, [""])
        assert prompter.prompts == [
            "Will this chain have a filament switch? (y/n, Enter keeps Yes): "
        ]
        assert (message, sel.bridgebox_switch) == ("Filament switch: Yes", True)

    def test_anything_else_is_refused(self, printer_tree: PrinterTree) -> None:
        sel = selection()
        message, _, _ = activate(SwitchOption(), printer_tree, sel, ["maybe"])
        assert (message, sel.bridgebox_switch) == (f"{RED}Enter y or n.{NC}", False)

    def test_end_of_input_stops_the_installer(self, printer_tree: PrinterTree) -> None:
        with pytest.raises(InstallerExit):
            activate(SwitchOption(), printer_tree, selection(), [])

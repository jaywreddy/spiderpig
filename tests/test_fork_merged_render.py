"""The plate shooter's command line: names, plate checks, a missing page. No browser."""

import pytest

from spiderpig import fork_merged_render as r

pytestmark = pytest.mark.construction


def test_names_and_defaults():
    assert r.PLATES == ("hero", "rest", "pour", "swing", "drive", "kit", "packed", "setup")
    assert r.name("hero", "light") == "hero"
    assert r.name("hero", "dark") == "hero-dark"
    assert r.OUT.parts[-4:] == ("agentlib", "pourer", "forms", "merged")


def test_rejects_unknown_plates(capsys):
    with pytest.raises(SystemExit) as e:
        r.main(["--plates", "hero,heroes"])
    assert e.value.code == 2
    assert "heroes" in capsys.readouterr().err


def test_missing_page_exits_2(tmp_path, capsys):
    assert r.main(["--html", str(tmp_path / "none.html"), "--plates", "hero"]) == 2
    assert "fork-page" in capsys.readouterr().err


def test_save_writes_webp_and_thumb(tmp_path):
    from io import BytesIO

    from PIL import Image

    buf = BytesIO()
    Image.new("RGB", (1600, 1000), (240, 236, 226)).save(buf, "PNG")
    path, size = r.save(buf.getvalue(), tmp_path / "out", tmp_path / "t", "kit-dark", 90)
    assert path == tmp_path / "out" / "kit-dark.webp"
    assert size == (1600, 1000)
    assert Image.open(tmp_path / "t" / "kit-dark.png").size == (720, 450)

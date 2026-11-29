import os

import pytest

from a465 import strokefont as sf


@pytest.mark.parametrize("ch", [c for c in sf.CHARSET if c != " "])
def test_every_character_has_strokes_inside_its_box(ch):
    adv, strokes = sf.glyph(ch)
    assert adv > 0 and strokes
    for s in strokes:
        assert len(s) >= 2
        for x, y in s:
            assert -1e-9 <= x <= adv + 1e-9
            assert -0.25 <= y <= 1.0 + 1e-9


def test_space_has_no_strokes_and_an_advance():
    adv, strokes = sf.glyph(" ")
    assert adv > 0 and strokes == []


def test_the_character_set_is_covered():
    for ch in "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789 .,-+/:!?":
        assert ch in sf.GLYPHS


def test_curves_are_short_polylines():
    for ch, (adv, strokes) in sf.GLYPHS.items():
        for s in strokes:
            assert len(s) - 1 <= 30


def test_lower_case_is_upper_case():
    assert sf.layout("angle", 20) == sf.layout("ANGLE", 20)
    assert sf.glyph("q") == sf.glyph("Q")


def test_unknown_character_raises_naming_it():
    with pytest.raises(ValueError, match="'@'"):
        sf.layout("AB@", 10)
    with pytest.raises(ValueError):
        sf.layout("", 10)
    with pytest.raises(ValueError):
        sf.layout("A", 0)


def test_layout_width_and_spacing():
    h = 20.0
    strokes, width = sf.layout("AB", h, spacing=0.25)
    adv_a, adv_b = sf.glyph("A")[0], sf.glyph("B")[0]
    assert width == pytest.approx((adv_a + adv_b) * h + 0.25 * h)
    xs_b = [x for s in strokes[len(sf.glyph("A")[1]):] for x, _ in s]
    assert min(xs_b) == pytest.approx((adv_a + 0.25) * h)
    assert max(xs_b) <= width + 1e-9
    ys = [y for s in strokes for _, y in s]
    assert min(ys) == pytest.approx(0.0) and max(ys) == pytest.approx(h)
    assert sf.layout("A", h)[1] == pytest.approx(adv_a * h)
    assert sf.layout("AA", h, spacing=0.5)[1] == pytest.approx(2 * adv_a * h + 0.5 * h)


def test_zero_differs_from_o():
    assert sf.glyph("0") != sf.glyph("O")
    assert sf.glyph("0")[0] < sf.glyph("O")[0]


def test_renderers_write_png_files(tmp_path):
    strokes, _ = sf.layout("ANGLE0", 25)
    one = sf.render_png(strokes, str(tmp_path / "a.png"))
    two = sf.render_specimen(str(tmp_path / "s.png"))
    for p in (one, two):
        assert os.path.getsize(p) > 1000
        with open(p, "rb") as f:
            assert f.read(8) == b"\x89PNG\r\n\x1a\n"

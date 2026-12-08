import pytest


@pytest.mark.parametrize("target", ["isaac", "gazebo"])
def test_report_emits_exact_lines_sorted_by_name_then_field(target, capsys):
    from asset_converter.loss_report import LossReport

    entries = [
        ("joint", "wrist", "effort", 10, "approximated", "clamped to limit"),
        ("sensor", "cam", "update_rate_hz", 30, "unsupported", "no clock"),
        ("sensor", "cam", "clip_near_m", 0.1, "approximated", "rounded"),
    ]
    expected = (
        f"conversion-loss: target={target} status=approximated "
        "field=sensor/cam.clip_near_m value=0.1 reason=rounded\n"
        f"conversion-loss: target={target} status=unsupported "
        "field=sensor/cam.update_rate_hz value=30 reason=no clock\n"
        f"conversion-loss: target={target} status=approximated "
        "field=joint/wrist.effort value=10 reason=clamped to limit\n"
    )
    for order in (entries, reversed(entries)):
        report = LossReport(target=target)
        for kind, name, field, value, status, reason in order:
            report.register(kind=kind, name=name, field=field, value=value,
                            status=status, reason=reason)
        report.emit()
        captured = capsys.readouterr()
        assert captured.err == expected
        assert captured.out == ""

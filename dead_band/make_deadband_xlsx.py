import csv
from collections import defaultdict
from openpyxl import Workbook
from openpyxl.chart import ScatterChart, Reference, Series

# data[motor][cmd] = {"raw": rpm, "compensated": rpm}
data = {0: defaultdict(dict), 1: defaultdict(dict)}

with open("deadband_check.csv") as f:
    for r in csv.DictReader(f):
        cmd = round(float(r["cmd"]), 3)
        for m in (0, 1):
            data[m][cmd][r["mode"]] = float(r["rpm%d" % m])

wb = Workbook()
wb.remove(wb.active)

for m in (0, 1):
    ws = wb.create_sheet("Motor%d" % m)
    ws.append(["cmd", "raw rpm", "compensated rpm"])
    for cmd in sorted(data[m]):
        ws.append([cmd, data[m][cmd].get("raw"), data[m][cmd].get("compensated")])

    ch = ScatterChart()
    ch.title = "Motor %d: speed vs command" % m
    ch.x_axis.title = "Command (duty)"
    ch.y_axis.title = "Speed (rpm)"
    ch.style = 13
    x = Reference(ws, min_col=1, min_row=2, max_row=ws.max_row)
    for col in (2, 3):
        y = Reference(ws, min_col=col, min_row=1, max_row=ws.max_row)
        s = Series(y, x, title_from_data=True)
        s.marker.symbol = "circle"
        ch.series.append(s)
    ch.width, ch.height = 18, 10
    ws.add_chart(ch, "E2")

wb.save("deadband_check.xlsx")
print("Saved deadband_check.xlsx")

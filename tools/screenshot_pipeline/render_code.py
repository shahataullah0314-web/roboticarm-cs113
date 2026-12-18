
import json, os, sys, html
os.environ["QT_QPA_PLATFORM"] = "offscreen"
from PyQt5.QtWidgets import QApplication
from PyQt5.QtGui import QTextDocument, QImage, QPainter, QFont, QColor, QFontDatabase
from PyQt5.QtCore import QRectF, Qt
from pygments import highlight
from pygments.lexers import get_lexer_by_name, get_lexer_for_filename
from pygments.formatters import HtmlFormatter

manifest = json.load(open(sys.argv[1]))
out_dir = sys.argv[2]
os.makedirs(out_dir, exist_ok=True)
LINES = 40
WIDTH = 1920
HEADER = 70
BG = "#272822"

LEXER_BY_EXT = {".xacro": "xml", ".urdf": "xml", ".sdf": "xml", ".world": "xml", ".rviz": "yaml",
                ".launch.py": "python", ".py": "python", ".yaml": "yaml", ".json": "json", ".md": "markdown",
                ".txt": "cmake", ".xml": "xml"}

def lexer_for(path):
    name = os.path.basename(path)
    if name == "CMakeLists.txt":
        return get_lexer_by_name("cmake")
    for ext, lexer in LEXER_BY_EXT.items():
        if name.endswith(ext):
            return get_lexer_by_name(lexer)
    try:
        return get_lexer_for_filename(path)
    except Exception:
        return get_lexer_by_name("text")

app = QApplication([])
mono = QFont("DejaVu Sans Mono")
mono.setPixelSize(19)
title_font = QFont("DejaVu Sans")
title_font.setPixelSize(22)
title_font.setBold(True)
small_font = QFont("DejaVu Sans")
small_font.setPixelSize(18)
formatter_style = "monokai"
written = []
for index, entry in enumerate(manifest, start=1):
    path, label = entry["path"], entry["label"]
    source = open(path, encoding="utf-8", errors="replace").read().expandtabs(4)
    lines = source.splitlines() or [""]
    lexer = get_lexer_by_name(entry['lexer']) if entry.get('lexer') else lexer_for(path)
    use_numbers = entry.get('linenos', True)
    prefix = entry.get('prefix', 'CS113_Code')
    pages = [lines[i:i + LINES] for i in range(0, len(lines), LINES)]
    for page_index, chunk in enumerate(pages, start=1):
        start = (page_index - 1) * LINES + 1
        if use_numbers:
            formatter = HtmlFormatter(noclasses=True, style=formatter_style, nobackground=True,
                                      linenos="inline", linenostart=start)
        else:
            formatter = HtmlFormatter(noclasses=True, style=formatter_style, nobackground=True)
        body = highlight("\n".join(chunk) + "\n", lexer, formatter)
        body = body.replace("<pre", "<pre style=\"white-space: pre-wrap; margin: 0; line-height: 135%; font-family: 'DejaVu Sans Mono'; font-size: 19px;\"", 1)
        import re as _re
        body = _re.sub(r'(<span style="[^"]*padding-right: 5px;[^"]*">[ \d]+)</span>', lambda m: m.group(1).replace('color: inherit', 'color: #8f908a') + '&nbsp;&nbsp;</span>', body)
        doc = QTextDocument()
        doc.setDefaultFont(mono)
        doc.setDocumentMargin(0)
        doc.setDefaultStyleSheet("pre { color: #f8f8f2; }")
        doc.setHtml("<div style=\"color:#f8f8f2; font-family: 'DejaVu Sans Mono'; font-size: 19px;\">" + body + "</div>")
        doc.setTextWidth(WIDTH - 80)
        height = max(1080, int(HEADER + 30 + doc.size().height() + 40))
        image = QImage(WIDTH, height, QImage.Format_RGB32)
        image.fill(QColor(BG))
        painter = QPainter(image)
        painter.setRenderHint(QPainter.TextAntialiasing)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(0, 0, WIDTH, HEADER, QColor("#1e1f1c"))
        for k, color in enumerate(("#ff5f56", "#ffbd2e", "#27c93f")):
            painter.setBrush(QColor(color))
            painter.setPen(Qt.NoPen)
            painter.drawEllipse(28 + k * 34, 24, 20, 20)
        painter.setPen(QColor("#e6e6e6"))
        painter.setFont(title_font)
        painter.drawText(QRectF(150, 0, WIDTH - 600, HEADER), Qt.AlignVCenter | Qt.AlignLeft, label)
        painter.setFont(small_font)
        painter.setPen(QColor("#a6e22e"))
        meta = "%s  |  lines %d-%d of %d  |  page %d/%d" % (entry.get("kind", lexer.name), start, start + len(chunk) - 1, len(lines), page_index, len(pages))
        painter.drawText(QRectF(WIDTH - 640, 0, 610, HEADER), Qt.AlignVCenter | Qt.AlignRight, meta)
        painter.translate(40, HEADER + 30)
        doc.drawContents(painter)
        painter.end()
        safe = label.replace("/", "_").replace(" ", "_")
        name = "%s_%02d_%s_p%d.png" % (prefix, index, safe, page_index)
        image.save(os.path.join(out_dir, name), "PNG")
        written.append(name)
print(json.dumps({"pages": len(written)}))

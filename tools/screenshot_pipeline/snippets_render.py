
import json, sys, html
from pygments import highlight
from pygments.lexers import get_lexer_by_name
from pygments.formatters import HtmlFormatter
items = json.load(open(sys.argv[1]))
out = {}
for item in items:
    path = item["path"]
    lines = open(path, encoding="utf-8").read().splitlines()
    chunk = "\n".join(lines[item["start"] - 1:item["end"]]) + "\n"
    if path.endswith((".xacro", ".urdf", ".sdf", ".xml", ".world")):
        lexer = get_lexer_by_name("xml")
    elif path.endswith(".yaml"):
        lexer = get_lexer_by_name("yaml")
    elif path.endswith("CMakeLists.txt"):
        lexer = get_lexer_by_name("cmake")
    else:
        lexer = get_lexer_by_name("python")
    formatter = HtmlFormatter(noclasses=True, style="friendly", nobackground=True, linenos="inline", linenostart=item["start"])
    out[item["key"]] = {"html": highlight(chunk, lexer, formatter), "file": path.split("/src/")[-1] if "/src/" in path else path.split("/")[-1],
                        "start": item["start"], "end": item["end"]}
json.dump(out, open(sys.argv[2], "w"))
print(len(out), "snippets")

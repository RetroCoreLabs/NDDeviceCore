"""Makes the reference pages of the site from the headers in include/, while the site is built.

One page for each header: the text at its top, then its constants, types and functions, each with the
comment above it, its place in the source, and for a function the code. The index page lists the
headers. Nothing is written into the repository.

What it understands is the way the headers of this library are written: a box of ** lines at the top,
one comment in front of each declaration, and declarations that begin in the first column.
"""
import glob
import os
import re

from mkdocs.structure.files import File

_root = ""
_repo = ""
_headers = []      # names, in the order of the index
_items = {}        # header -> list of items
_banner = {}       # header -> lines of the box at its top
_where = {}        # name of a declaration -> header it is on the page of
_code = {}         # function -> (source file, line, text)
_includes = {}     # file -> headers it includes

# The order of the index, and which headers belong together. A header that is not named here ends up
# under "Other", so a new one is never lost.
_GROUPS = [
    ("The interface", ["nd_device", "nd_bus_hal", "nd_dma", "nd_storage", "nd_char", "nd_trace"]),
    ("Discs and tapes", ["nd_floppy_dma", "nd_smd", "nd_winchester", "nd_tape400"]),
    ("SCSI", ["nd_scsi", "nd_scsi_disc", "nd_scsi_tape", "nd_tape", "nd_scsi_target", "nd_scsi_bus",
              "nd_ncr5386", "nd_scsi_bytes"]),
    ("Terminal, printer, line and memory", ["nd_terminal", "nd_lineprinter", "nd_hdlc", "nd_memcard"]),
    ("Demo", ["nd_demo_dma"]),
]


def _read(path):
    with open(path, encoding="utf-8") as handle:
        return handle.read().replace("\r\n", "\n")


# ---- reading the headers ------------------------------------------------------------------------

def _comment_lines(text):
    """The text of a /* */ comment without its frame, one entry for each line."""
    body = re.sub(r"^/\*[*!]?<?", "", text.strip())
    body = re.sub(r"\*+/$", "", body)
    lines = [re.sub(r"^\s*\* ?", "", line) if number else line.strip()
             for number, line in enumerate(body.split("\n"))]
    lines = [re.sub(r"\s*\*?$", "", line) for line in lines]
    while lines and not lines[0].strip():
        lines.pop(0)
    while lines and not lines[-1].strip():
        lines.pop()
    return lines


def _box_lines(text):
    """The text of the ** box ** at the top of a file."""
    lines = []
    for line in text.split("\n"):
        inside = re.match(r"^\*\* ?(.*?)\s*\**\s*$", line)
        if inside and "***" not in line:
            lines.append(inside.group(1).rstrip())
    while lines and (not lines[-1] or lines[-1] == "Ronny Hansen"):
        lines.pop()
    return lines


def _end_of(text, start):
    """Where the declaration that begins at start ends: after its ; or, for a function with a
    body, after its closing brace."""
    depth = 0
    seen_paren = False
    at = start
    while at < len(text):
        if text.startswith("/*", at):
            at = text.index("*/", at) + 2
            continue
        char = text[at]
        if char == "(" and depth == 0:
            seen_paren = True
        if char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            is_type = re.match(r"(typedef|struct|enum|union)\b", text[start:])
            if depth == 0 and seen_paren and not is_type:
                return at + 1
        elif char == ";" and depth == 0:
            return at + 1
        at += 1
    raise ValueError("a declaration without an end: " + text[start:start + 60])


def _name_of(code):
    """(kind, name) of a declaration."""
    bare = re.sub(r"/\*.*?\*/", "", code, flags=re.S).strip()
    if bare.startswith("#define"):
        return "constant", re.match(r"#define\s+(\w+)", bare).group(1)
    if bare.startswith("typedef"):
        pointer = re.match(r"typedef[^{;]*\(\s*\*\s*(\w+)\s*\)", bare)
        if pointer:
            return "type", pointer.group(1)
        return "type", re.search(r"(\w+)\s*;$", bare).group(1)
    tagged = re.match(r"(?:struct|enum|union)\s+(\w+)\s*(?:\{|;)", bare)
    if tagged:
        return "type", tagged.group(1)
    unnamed = re.match(r"enum\s*\{\s*(\w+)", bare)
    if unnamed:
        return "constant", unnamed.group(1)
    function = re.search(r"(\w+)\s*\(", re.sub(r"__attribute__\s*\(\(.*?\)\)", "", bare))
    return "function", function.group(1)


def _heading(lines):
    """The first line of the box, with the next ones while a bracket is open. Returns it and the rest."""
    first, rest = lines[0], lines[1:]
    while first.count("(") > first.count(")") and rest and rest[0].strip():
        first, rest = first + " " + rest[0].strip(), rest[1:]
    return [first.strip(" -")] + rest


def _parse(name):
    text = _read(os.path.join(_root, "include", name + ".h"))
    box = re.match(r"/\*{5,}\n.*?\*{5,}/\n", text, re.S)
    _banner[name] = _heading(_box_lines(box.group(0)))
    items = []
    at = box.end()
    comment = None
    while at < len(text):
        rest = text[at:]
        blank = re.match(r"\s+", rest)
        if blank:
            if blank.group(0).count("\n") > 1:
                comment = None          # a comment by itself: about the section, not the next line
            at += blank.end()
            continue
        if rest.startswith("/*"):
            end = text.index("*/", at) + 2
            comment = text[at:end]
            at = end
            continue
        if rest.startswith("#"):
            line = re.match(r"(?:[^\n]*\\\n)*[^\n]*", rest).group(0)
            define = re.match(r"#define\s+(\w+)(.*)", line, re.S)
            known = [found for item in items for found in item["names"]]
            if (define and define.group(1) != name.upper() + "_H" and define.group(2).strip()
                    and define.group(1) not in known):
                # A row of #defines under one comment is one item.
                last = items[-1] if items else None
                if comment is None and last and last["kind"] == "constant" and last["end"] == at:
                    last["code"] += "\n" + line
                    last["names"].append(define.group(1))
                    last["end"] = at + len(line) + 1
                else:
                    items.append({"kind": "constant", "names": [define.group(1)], "comment": comment,
                                  "code": line, "line": text.count("\n", 0, at) + 1,
                                  "end": at + len(line) + 1})
            comment = None
            at += len(line)
            continue
        if rest.startswith("extern \"C\"") or rest.startswith("}"):
            at += rest.index("\n")
            comment = None
            continue
        end = _end_of(text, at)
        code = text[at:end]
        kind, found = _name_of(code)
        # "typedef struct x x;" only says that the struct comes later.
        ahead = re.match(r"(?:typedef )?struct (\w+)(?: \1)?;$", code)
        if not (ahead and re.search(r"struct " + ahead.group(1) + r"\s*\{", text)):
            items.append({"kind": kind, "names": [found], "comment": comment, "code": code,
                          "line": text.count("\n", 0, at) + 1, "end": end + 1})
        comment = None
        at = end
    _items[name] = items
    for item in items:
        for found in item["names"]:
            _where[found] = (name, item["names"][0])


def _find_code():
    """The functions in src/, by name."""
    for path in sorted(glob.glob(os.path.join(_root, "src", "*.[ch]"))):
        text = _read(path)
        name = os.path.basename(path)
        _includes["src/" + name] = re.findall(r'#include "(\w+)\.h"', text)
        for found in re.finditer(r"^(?!static|typedef|#)[A-Za-z_][^\n;={}]*?\b(nd_\w+)\([^;{}]*\)\s*\n\{", text, re.M):
            end = text.index("\n}\n", found.start()) + 2
            _code[found.group(1)] = ("src/" + name, text.count("\n", 0, found.start()) + 1,
                                     text[found.start():end])
    for name in _headers:
        _includes["include/" + name + ".h"] = re.findall(
            r'#include "(\w+)\.h"', _read(os.path.join(_root, "include", name + ".h")))


# ---- writing the pages --------------------------------------------------------------------------

def _link(name, page):
    header, first = _where[name]
    return "[`%s`](%s#%s)" % (name, "" if header == page else header + ".md", first)


def _prose(text, page):
    """One paragraph as Markdown: names that have an entry become links, the rest is plain text."""
    out = []
    for part in re.split(r"(`[^`]+`)", text):
        if part.startswith("`"):
            out.append(part)
            continue
        part = re.sub(r"([\\*_\[\]#|~])", r"\\\1", part).replace("<", "&lt;").replace(">", "&gt;")

        def word(match):
            plain = match.group(0).replace("\\_", "_")
            return _link(plain, page) if plain in _where else match.group(0)
        out.append(re.sub(r"\b[A-Za-z](?:\w|\\_)*\w\b", word, part))
    return "".join(out)


def _render(lines, page):
    """Comment text: flowing paragraphs as text, everything that is set out in columns as it stands."""
    out = []
    block = []

    def flush():
        if not block:
            return
        plain = [line for line in block if line.strip()]
        columns = any(re.match(r"\s{2,}\S", line) or re.search(r"\S {3,}\S", line) or "|" in line
                      or re.match(r"\s*[-=]{4,}", line) for line in plain)
        if columns:
            out.append("```text\n" + "\n".join(block) + "\n```")
        else:
            out.append(_prose(" ".join(line.strip() for line in plain), page))
        block.clear()

    for line in lines:
        if line.strip():
            block.append(line)
        else:
            flush()
    flush()
    return "\n\n".join(out)


def _render_comment(comment, page):
    if comment is None:
        return ""
    text, tags = [], []
    for line in _comment_lines(comment):
        tag = re.match(r"\s*@(param|return)s?\s*(.*)", line)
        if tag:
            words = tag.group(2)
            if tag.group(1) == "param":
                name, _, words = words.partition(" ")
                tags.append(["`%s`" % name, [words]])
            else:
                tags.append(["**Returns**", [words]])
        elif tags and line.strip():
            tags[-1][1].append(line)
        elif tags:
            tags.append(None)
        else:
            text.append(line)
    out = _render(text, page)
    tags = [tag for tag in tags if tag]
    if tags:
        out += "\n\n"
        for name, words in tags:
            out += "- %s: %s\n" % (name, _prose(" ".join(word.strip() for word in words), page))
    return out


def _source(path, line=None):
    return "[%s%s](%s/blob/main/%s%s)" % (path, " line %d" % line if line else "", _repo, path,
                                          "#L%d" % line if line else "")


def _fold(title, code):
    return "??? note \"%s\"\n\n    ```c\n%s\n    ```\n" % (
        title, "\n".join(("    " + line).rstrip() for line in code.split("\n")))


def _page(name):
    banner = _banner[name]
    out = ["# %s.h\n" % name, "**%s**\n" % _prose(banner[0], ""),
           _render(banner[1:], name) + "\n"]
    uses = [other for other in _includes["include/" + name + ".h"] if other in _items]
    used_by = [path for path, others in sorted(_includes.items()) if name in others]
    out.append("Source: " + _source("include/" + name + ".h"))
    if uses:
        out.append("\nUses: " + ", ".join("[%s.h](%s.md)" % (other, other) for other in uses))
    if used_by:
        out.append("\nUsed by: " + ", ".join(
            "[%s](%s.md)" % (os.path.basename(path), os.path.basename(path)[:-2])
            if path.startswith("include/") else _source(path) for path in used_by))
    for kind, title in (("function", "Functions"), ("type", "Types"), ("constant", "Constants")):
        chosen = [item for item in _items[name] if item["kind"] == kind]
        if not chosen:
            continue
        out.append("\n## %s\n" % title)
        for item in chosen:
            first = item["names"][0]
            out.append("### %s { #%s }\n" % (first.replace("_", "\\_"), first))
            text = _render_comment(item["comment"], name)
            if text:
                out.append(text + "\n")
            code = item["code"]
            in_header = kind == "function" and "{" in code
            shown = code[:code.index("{")].rstrip() + ";" if in_header else code
            out.append("```c\n%s\n```\n" % shown)
            out.append(_source("include/" + name + ".h", item["line"]) + "\n")
            if in_header:
                out.append(_fold("The code", code))
            elif first in _code and kind == "function":
                path, line, body = _code[first]
                out.append(_fold("The code, %s line %d" % (path, line), body))
    return "\n".join(out)


def _index():
    out = ["# Reference\n",
           "Every header of the library, with its types and functions. A program includes the headers of the "
           "devices it uses; each of them includes what it needs.\n",
           "Four words come back in the comments. The *consumer* is the program that uses the library. The *seam* is "
           "the interface between the two. The *references* or *oracles* are older emulators of the same cards that "
           "a device was compared with: [nd100x](https://github.com/RetroCoreLabs/nd100x) in C and "
           "[RetroCore](https://github.com/RetroCoreLabs/RetroCore) in C#. *Core* is one emulated card, or one of the "
           "two processors of the RP2350 chip.\n"]
    for title, names in _groups():
        out.append("\n## %s\n\n| Header | What it is |\n|---|---|" % title)
        for name in names:
            out.append("| [%s.h](%s.md) | %s |" % (name, name, _prose(_banner[name][0], "")))
    return "\n".join(out) + "\n"


def _groups():
    named = [name for _, names in _GROUPS for name in names]
    rest = [name for name in _headers if name not in named]
    return _GROUPS + ([("Other", rest)] if rest else [])


# ---- MkDocs -------------------------------------------------------------------------------------

def on_config(config):
    global _root, _repo
    _root = os.path.abspath(config["docs_dir"])
    _repo = config["repo_url"].rstrip("/")
    for table in (_items, _banner, _where, _code, _includes):
        table.clear()
    _headers[:] = sorted(os.path.basename(path)[:-2]
                         for path in glob.glob(os.path.join(_root, "include", "*.h")))
    for name in _headers:
        _parse(name)
    _find_code()
    if not any("Reference" in entry for entry in config["nav"]):
        reference = [{"Overview": "reference/README.md"}]
        for title, names in _groups():
            reference.append({title: [{name + ".h": "reference/%s.md" % name} for name in names]})
        config["nav"].insert(-2, {"Reference": reference})
    return config


def on_files(files, config):
    files.append(File.generated(config, "reference/README.md", content=_index()))
    for name in _headers:
        files.append(File.generated(config, "reference/%s.md" % name, content=_page(name)))
    return files


def on_page_markdown(markdown, page, config, files):
    """A link to a header in a guide leads to its page here; on GitHub it leads to the file."""
    depth = page.file.src_uri.count("/")
    return re.sub(r"\]\((?:\.\./)*include/(\w+)\.h\)", r"](" + "../" * depth + r"reference/\1.md)", markdown)


def on_page_context(context, page, config, nav):
    if page.file.src_uri.startswith("reference/"):
        page.edit_url = None        # there is no such file to edit
    return context

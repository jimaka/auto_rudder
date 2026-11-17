"""Chinese typography within the original PDF's fixed figure/equation anchors."""
import html
import re

import pymupdf as fitz

from build_translation import markup


def frozen(job):
    return (job["kind"] == "table"
            or (not job["bold"] and job["source"] != "References"
                and job["rect"][2] - job["rect"][0] < 100 and len(job["text"]) < 12)
            or bool(re.match(r"^(?:Fig\.|Table)\s", job["source"]))
            or (job["page"], job["block"]) in {
                (1, 2), (1, 3), (1, 5), (1, 6), (1, 7), (1, 11),
                (4, 3), (21, 3),
            })


def content(job):
    text = job["text"]
    if job["source"] == "References":
        return f'<h2 id="j{job["block"]}">{markup(text)}</h2>'
    if job["bold"]:
        level = len(re.match(r"[\dA.]+", text)[0].split("."))
        return f'<h{min(level + 1, 4)} id="j{job["block"]}">{markup(text)}</h{min(level + 1, 4)}>'
    parts = []
    for i, line in enumerate(text.splitlines()):
        if not line.strip():
            continue
        cls = "bullet" if line.startswith("– ") else "para"
        if job["page"] >= 19 and (job["page"] > 19 or job["block"] >= 26):
            cls = "reference"
        # Preserve continuation text exactly; no invented sentence boundaries.
        parts.append(f'<p class="{cls}">{markup(line)}</p>')
    return f'<div id="j{job["block"]}">' + "".join(parts) + "</div>"


def stylesheet(base, size, lineheight=1.5):
    return base + f"""
    body,div,p,h2,h3,h4 {{margin:0;padding:0;}}
    body {{font-size:{size}pt;line-height:{lineheight};}}
    p {{margin-bottom:4pt;}}
    h2 {{font-size:{size + 1.4}pt;line-height:1.35;margin-top:10pt;margin-bottom:5pt;font-weight:bold;}}
    h3 {{font-size:{size + .6}pt;line-height:1.35;margin-top:9pt;margin-bottom:4pt;font-weight:bold;}}
    h4 {{font-size:{size}pt;line-height:1.35;margin-top:8pt;margin-bottom:4pt;font-weight:bold;}}
    p.bullet {{margin-left:10pt;text-indent:-10pt;margin-bottom:5pt;}}
    p.reference {{margin-bottom:2pt;}}
    """


def measure(text, css, width, archive):
    story = fitz.Story(text, user_css=css, archive=archive)
    more, rect = story.place(fitz.Rect(0, 0, width, 10000))
    if more:
        raise RuntimeError("Unexpected oversized text group")
    return fitz.Rect(rect).height


def draw_page(page, source_page, jobs, css_base, archive):
    fixed = [j for j in jobs if frozen(j)]
    flow = [j for j in jobs if not frozen(j)]
    translated_blocks = {j["block"] for j in jobs if j["kind"] == "block"}
    obstacles = [fitz.Rect(b["bbox"]) for i, b in enumerate(source_page.get_text("dict")["blocks"])
                 if i not in translated_blocks]
    obstacles.extend(fitz.Rect(j["rect"]) for j in fixed)
    groups = []
    for left, right in ((51.036, 289.15), (306.159, 544.27)):
        column = sorted([j for j in flow if (j["rect"][0] < 300) == (left < 300)], key=lambda j:j["rect"][1])
        relevant = [r for r in obstacles if min(r.x1, right) - max(r.x0, left) > 2]
        runs = []
        for job in column:
            if runs:
                last = fitz.Rect(runs[-1][-1]["rect"])
                here = fitz.Rect(job["rect"])
                barrier = any(r.y1 > last.y1 + .3 and r.y0 < here.y0 - .3 for r in relevant)
            else:
                barrier = True
            if barrier:
                runs.append([])
            runs[-1].append(job)
        for run in runs:
            start, end = run[0]["rect"][1], run[-1]["rect"][3]
            following = [r.y0 for r in relevant if r.y0 >= end - .1]
            bottom = min(719, min(following, default=724) - 5)
            # Font bounding boxes can protrude beyond the visible equation ink.
            bottom = max(end, bottom)
            groups.append((run, fitz.Rect(left, start, right, bottom)))

    report = []
    for run, rect in groups:
        text = "".join(content(j) for j in run)
        reference = run[0]["page"] >= 19
        preferred = 9.5 if reference else 11.0
        size, lineheight = preferred, 1.5
        css = stylesheet(css_base, size, lineheight)
        needed = measure(text, css, rect.width, archive)
        # Fit explicitly, without invisible per-block automatic shrinking.
        while needed + 1 > rect.height and size > 8.5:
            size = round(size - .1, 2)
            css = stylesheet(css_base, size, lineheight)
            needed = measure(text, css, rect.width, archive)
        while needed + 1 > rect.height and lineheight > 1.2:
            lineheight = round(lineheight - .05, 2)
            css = stylesheet(css_base, size, lineheight)
            needed = measure(text, css, rect.width, archive)
        if needed + 1 > rect.height:
            raise RuntimeError(f"Flow overflow: {page.number+1}, {[j['block'] for j in run]}, {needed} > {rect.height}")
        # Keep short introductions visually attached to the formula below them.
        if len(run) == 1 and needed < 48 and rect.height - needed > 18 and rect.y1 < 710:
            rect.y0 = rect.y1 - needed - 1
        spare, scale = page.insert_htmlbox(rect, text, css=css, archive=archive, scale_low=1)
        if spare < 0 or scale != 1:
            raise RuntimeError("Unexpected flow scaling")
        report.append(dict(page=page.number+1, blocks=[j["block"] for j in run], kind="flow",
                           rect=list(rect), size=size, lineheight=lineheight, used_height=needed,
                           effective_size=size, scale=scale, text="\n".join(j["text"] for j in run)))

    for job in fixed:
        rect = fitz.Rect(job["rect"])
        text, size, lineheight = markup(job["text"]), job["size"], 1.3
        if job["kind"] == "table":
            lineheight = 1.12
            if job["source"] == "Item":
                rect.x1 += 4
        elif (job["page"],job["block"]) == (1,3):
            text = "具有输出约束的 MMG 与 FNN<br/>力/力矩级融合船舶操纵混合模型"
            size, lineheight = 18, 1.4
            rect.y0 = 107
            rect.y1 = 164
        elif (job["page"],job["block"]) == (1,6):
            text = '<b>摘要</b><br/>' + markup(job["text"].split("\n",1)[1])
            size, lineheight = 11, 1.5
        elif (job["page"],job["block"]) == (1,7):
            text = '<b>关键词</b>' + markup(job["text"].removeprefix("关键词"))
            rect.x1, rect.y1 = 544.27, 479
            size = 9.5
        elif job["kind"] == "block" and re.match(r"^(?:Fig\.|Table)\s",job["source"]):
            # Retain the original caption anchoring and table-column limits.
            size = 9
            text = re.sub(r"^((?:图|表)\s*\d+)", r"<b>\1</b>", text)
        if rect.height < 15:
            rect.y0 -= .5
            rect.y1 += 1.5
        css = css_base + f'body{{font-size:{size}pt;line-height:{lineheight};font-weight:{"bold" if job["bold"] else "normal"};}}'
        spare, scale = page.insert_htmlbox(rect, text, css=css, archive=archive, scale_low=.6)
        if spare < 0:
            raise RuntimeError(f"Fixed text overflow: {job['page']}:{job['block']}")
        report.append(dict(page=job["page"],blocks=[job["block"]],kind=job["kind"],rect=list(rect),
                           size=size,lineheight=lineheight,scale=scale,effective_size=size*scale,text=job["text"]))
    return report

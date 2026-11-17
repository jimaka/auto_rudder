#!/usr/bin/env python3
"""Translate text in place while retaining original page, image and equation content.

Requires PyMuPDF >= 1.25 and the local Noto Sans CJK SC fonts.
Translation text is reviewed human-readable content in translation.txt.
"""
import hashlib
import html
import json
from collections import Counter
from pathlib import Path
import re
import tempfile

import pymupdf as fitz

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SOURCE = ROOT / "s00773-026-01115-0.pdf"
OUTPUT = ROOT / "pdf_output/s00773-026-01115-0_中文译本_保留原版式.pdf"
FONT_DIR = Path("/home/jim/.local/share/fonts")
REGULAR = FONT_DIR / "NotoSansCJKsc-Regular.ttf"
BOLD = FONT_DIR / "NotoSansCJKsc-Bold.ttf"


def read_translations():
    text = (HERE / "translation.txt").read_text(encoding="utf-8")
    result = {}
    for match in re.finditer(r"^@@ (\d+):(\d+)\n(.*?)(?=^@@ |\Z)", text, re.M | re.S):
        key = (int(match[1]), int(match[2]))
        if key in result:
            raise ValueError("Duplicate translation: " + str(key))
        result[key] = match[3].strip()
    return result


TABLE_TEXT = {
    "Symbol": "符号", "Description": "说明",
    "Mass of the ship": "船舶质量",
    "Added mass in the ship’s surge direction": "纵荡附加质量",
    "Added mass in the ship’s sway direction": "横荡附加质量",
    "Position of the center of gravity from the ship’s origin": "重心相对船体原点的位置",
    "Moment of inertia of the ship": "船舶转动惯量", "Added moment of inertia": "附加转动惯量",
    "Item": "项目", "Value": "数值", "Parameter": "参数",
    "Test type": "试验类型", "Test Name": "试验名称", "Model": "模型",
    "Rudder angle": "舵角", "Propeller rotation number": "螺旋桨转速",
    "Turning test": "回转试验", "Zigzag test": "Z 形试验", "Random maneuver": "随机操纵",
    "Turning Test": "回转试验", "Zigzag Test": "Z 形试验", "Random Maneuver": "随机操纵",
    "Berthing Maneuver": "靠泊操纵", "Berthing maneuver": "靠泊操纵",
    "Berthing": "靠泊", "Random": "随机", "Maneuver": "操纵",
    "Duration [s]": "时长 [s]", "Total": "总计", "Hybrid": "混合",
    "Layer": "层", "Units": "单元", "Activation function": "激活函数",
    "Input": "输入", "Hidden 1": "隐藏层 1", "Hidden 2": "隐藏层 2", "Output": "输出",
    "Linear": "线性",
    "Turning 20◦Test": "20° 回转试验", "Turning 35◦Test": "35° 回转试验",
    "Zigzag 20◦/20◦Test": "20°/20° Z 形试验", "Zigzag 30◦/30◦Test": "30°/30° Z 形试验",
    "Turning 20◦test": "20° 回转试验", "Turning 35◦test": "35° 回转试验",
    "Zigzag 20◦/20◦test": "20°/20° Z 形试验", "Zigzag 30◦/30◦test": "30°/30° Z 形试验",
    "Table 9 MMG model": "表 9　MMG 模型", "parameters": "参数",
}
TABLE_PREFIX = {
    "Length between perpendicular:": "垂线间长：", "Ship breadth:": "船宽：",
    "Ship draft:": "吃水：", "Diameter of propeller:": "螺旋桨直径：",
    "Area of rudder:": "舵面积：", "Diameter of bow thruster:": "艏侧推直径：",
    "Diameter of stern thruster:": "艉侧推直径：", "Mass:": "质量",
    "Longitudinal center of gravity:": "纵向重心位置：",
    "Transverse projected area:": "横向投影面积：", "Lateral projected area:": "侧向投影面积：",
    "Block coefﬁcient:": "方形系数：",
}
TABLE_BLOCKS = {
    4: range(15, 22), 8: range(16, 29),
    9: [2, 3, 4, 5, 14, 18, 19, 20, 21, 22, 23, 24, 25],
    10: [2, 3, 4, 5, 6] + list(range(16, 35)),
    11: range(2, 21), 19: [1],
}


def union_rect(spans):
    result = fitz.Rect(spans[0]["bbox"])
    for span in spans[1:]:
        result |= fitz.Rect(span["bbox"])
    return result


def markup(text):
    # Common technical identifiers retain their original uppercase/lowercase.
    text = text.replace("Uₜ", "U_T").replace("γₜ", "γ_T").replace("Uₐ", "U_A").replace("γₐ", "γ_A")
    text = text.replace("D⁽ᵗʳᵃⁱⁿ⁾", "D（训练集）")
    text = text.replace("μ_F,j⁽ᵗʳᵃⁱⁿ⁾", "μ_F,j（训练集）").replace("σ_F,j⁽ᵗʳᵃⁱⁿ⁾", "σ_F,j（训练集）")
    return "<br/>".join(html.escape(line) for line in text.splitlines())


def make_jobs(doc, translations):
    jobs = []
    for page in doc:
        number = page.number + 1
        blocks = page.get_text("dict")["blocks"]
        for block_id, block in enumerate(blocks):
            key = (number, block_id)
            if key in translations:
                spans = [s for line in block["lines"] for s in line["spans"]]
                rect = fitz.Rect(block["bbox"])
                source_text = "\n".join("".join(s["text"] for s in line["spans"]) for line in block["lines"])
                font_size = max(s["size"] for s in spans)
                heading = len(source_text.splitlines()) == 1 and bool(re.match(r"(?:[1-6](?:\.\d+)*|A(?:\.\d+)?)\s", source_text))
                if heading:
                    rect.x1 = 289.15 if rect.x0 < 300 else 544.27
                    font_size = min(font_size, 11.5)
                elif number == 1 and block_id == 3:
                    rect.x1 = 544.27
                    font_size = 17
                elif number == 1 and block_id == 5:
                    rect.x1 = 544.27
                    font_size = 7.8
                elif number == 21 and block_id == 3:
                    rect.y1 += 8
                    font_size = 8
                else:
                    font_size = min(font_size, 9.6)
                # Retain original block height, with the actual small-glyph bounds.
                jobs.append(dict(page=number, block=block_id, rect=list(rect), spans=spans,
                                 text=translations[key], size=font_size, bold=heading or (number == 1 and block_id == 3),
                                 kind="block", source=source_text))
            elif block_id in TABLE_BLOCKS.get(number, []) and block.get("type") == 0:
                for line in block["lines"]:
                    spans = line["spans"]
                    source_text = "".join(s["text"] for s in spans)
                    if source_text in TABLE_TEXT:
                        jobs.append(dict(page=number, block=block_id, rect=list(union_rect(spans)), spans=spans,
                                         text=TABLE_TEXT[source_text], size=8.0, bold=False, kind="table", source=source_text))
                    elif number == 8:
                        # Translate the English label alone: keep mathematical symbols and units untouched.
                        for span in spans:
                            if span["text"].strip() in TABLE_PREFIX:
                                jobs.append(dict(page=number, block=block_id, rect=list(fitz.Rect(span["bbox"])), spans=[span],
                                                 text=TABLE_PREFIX[span["text"].strip()], size=8.0, bold=False,
                                                 kind="table", source=span["text"]))
    return jobs


def image_signature(page):
    return sorted((tuple(round(x, 3) for x in item["bbox"]), item["digest"].hex())
                  for item in page.get_image_info(hashes=True))


def subtract_rect(rect, protected):
    intersection = rect & protected
    if intersection.is_empty:
        return [rect]
    return [part for part in (
        fitz.Rect(rect.x0, rect.y0, rect.x1, intersection.y0),
        fitz.Rect(rect.x0, intersection.y1, rect.x1, rect.y1),
        fitz.Rect(rect.x0, intersection.y0, intersection.x0, intersection.y1),
        fitz.Rect(intersection.x1, intersection.y0, rect.x1, intersection.y1),
    ) if part.width > 0.005 and part.height > 0.005]


def characters(page):
    for block in page.get_text("rawdict")["blocks"]:
        for line in block.get("lines", []):
            for span in line["spans"]:
                yield from span["chars"]


def subset_translation_fonts(folder, translations):
    # Subset only the NEW fonts, once. Never rewrite the source math fonts.
    from fontTools import subset
    text = "".join(translations.values()) + "".join(TABLE_TEXT.values()) + "".join(TABLE_PREFIX.values())
    text += "中文译本（非官方）｜保留原页码、公式及图片；图内文字保留原文。原作：Hatayama 等，2026；CC BY 4.0。"
    text += "".join(chr(n) for n in range(32, 127)) + "训练集"
    for path in (REGULAR, BOLD):
        options = subset.Options()
        # Noto CJK has CID-keyed CFF outlines: preserve glyph IDs so PDF CIDs
        # still refer to the intended Chinese glyph after subsetting.
        options.retain_gids = True
        font = subset.load_font(str(path), options)
        sub = subset.Subsetter(options=options)
        sub.populate(text=text)
        sub.subset(font)
        subset.save_font(font, str(folder / path.name), options)


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--layout", choices=("original", "optimized"), default="original")
    args = parser.parse_args()
    optimized = args.layout == "optimized"
    output = OUTPUT.with_name("s00773-026-01115-0_中文译本_排版优化版.pdf") if optimized else OUTPUT
    report_prefix = "optimized_" if optimized else ""
    if not REGULAR.exists() or not BOLD.exists():
        raise FileNotFoundError("Noto Sans CJK SC fonts required: " + str(FONT_DIR))
    fitz.TOOLS.set_small_glyph_heights(True)
    original = fitz.open(SOURCE)
    doc = fitz.open(SOURCE)
    translations = read_translations()
    jobs = make_jobs(original, translations)
    assert sum(j["kind"] == "block" for j in jobs) == len(translations)
    # Capture every character that is NOT selected for translation. Validate it after editing.
    selected = {}
    for job in jobs:
        selected.setdefault(job["page"], []).extend(fitz.Rect(s["bbox"]) for s in job["spans"])
    protected, protected_boxes = [], []
    for page in original:
        chars = []
        for char in characters(page):
            box = fitz.Rect(char["bbox"])
            # MTEX maps parentheses to newline / vertical-tab: these are real glyphs.
            if char["c"] != " " and not any(r.contains((box.tl + box.br) * 0.5) for r in selected.get(page.number + 1, [])):
                chars.append((char["c"], char["origin"][0], char["origin"][1]))
        protected.append(chars)
        keys = set(chars)
        fitz.TOOLS.set_small_glyph_heights(False)
        protected_boxes.append([fitz.Rect(c["bbox"]) for c in characters(page)
                                if (c["c"], *c["origin"]) in keys])
        fitz.TOOLS.set_small_glyph_heights(True)
    css_base = """
    @font-face { font-family: zh; src: url(NotoSansCJKsc-Regular.ttf); }
    @font-face { font-family: zh; src: url(NotoSansCJKsc-Bold.ttf); font-weight: bold; }
    * { margin:0; padding:0; }
    body { font-family:zh; color:#000; }
    """
    font_temp = tempfile.TemporaryDirectory(prefix="mmg-translation-fonts-")
    subset_translation_fonts(Path(font_temp.name), translations)
    archive = fitz.Archive(font_temp.name)
    layout = []
    for page in doc:
        page_jobs = [j for j in jobs if j["page"] == page.number + 1]
        for job in page_jobs:
            for span in job["spans"]:
                if span["text"].strip():
                    r = fitz.Rect(span["bbox"])
                    # Inset avoids accidentally removing a touching neighbouring glyph.
                    r.x0 += 0.02; r.x1 -= 0.02
                    r.y0 += 0.03; r.y1 -= 0.03
                    pieces = [r]
                    # MuPDF redaction uses full font boxes, which can extend into
                    # adjacent lines. Exclude every protected original glyph box.
                    for box in protected_boxes[page.number]:
                        if r.intersects(box):
                            pieces = [part for piece in pieces for part in subtract_rect(piece, box + (-.01,-.01,.01,.01))]
                    for piece in pieces:
                        page.add_redact_annot(piece, fill=False, cross_out=False)
        if page_jobs:
            page.apply_redactions(images=0, graphics=0, text=0)
        if optimized:
            from optimized_layout import draw_page
            layout.extend(draw_page(page, original[page.number], page_jobs, css_base, archive))
        for job in ([] if optimized else page_jobs):
            rect = fitz.Rect(job["rect"])
            # Short headings/labels need the typographic line box beyond glyph height.
            if rect.height < 15:
                rect.y0 -= 0.5
                rect.y1 += 1.5
            if job["kind"] == "table" and job["source"] == "Item":
                rect.x1 += 4
            lineheight = 1.12 if job["kind"] == "table" else 1.3
            weight = "bold" if job["bold"] else "normal"
            css = css_base + f"body {{font-size:{job['size']}pt; line-height:{lineheight}; font-weight:{weight};}}"
            spare, scale = page.insert_htmlbox(rect, markup(job["text"]), css=css, archive=archive, scale_low=0.6)
            if spare < 0:
                raise RuntimeError(f"Text does not fit: {job['page']}:{job['block']} {job['source'][:50]}")
            layout.append({k:job[k] for k in ("page", "block", "kind", "size", "source", "text")} |
                          {"rect":list(rect), "scale":scale, "effective_size":scale*job["size"]})
        print(f"Page {page.number+1}: translated {len(page_jobs)} regions", flush=True)
    note = "中文译本（非官方）｜保留原页码、公式及图片；图内文字保留原文。原作：Hatayama 等，2026；CC BY 4.0。"
    doc[0].insert_htmlbox(fitz.Rect(51, 761, 544, 781), html.escape(note),
                         css=css_base + "body {font-size:6.4pt;line-height:1.1}", archive=archive)
    if optimized:
        expected_jobs = Counter((j["page"], j["block"]) for j in jobs)
        rendered_jobs = Counter((entry["page"], block) for entry in layout for block in entry["blocks"])
        if expected_jobs != rendered_jobs:
            raise RuntimeError("Optimized layout omitted or duplicated a translation region")
        toc = [[1, "摘要", 1]]
        for job in jobs:
            if job["bold"] and (job["page"], job["block"]) != (1, 3):
                number = re.match(r"[\dA.]+", job["text"])[0]
                toc.append([len(number.split(".")), job["text"], job["page"]])
            elif job["source"] == "References":
                toc.append([1, job["text"], job["page"]])
        doc.set_toc(toc)
    doc.set_metadata(dict(original.metadata, title="MMG 与 FNN 力/力矩级融合船舶操纵混合模型（中文译本）",
                          subject="原文 DOI: 10.1007/s00773-026-01115-0；非官方中文翻译，原页式、公式及图片保留",
                          keywords="MMG; FNN; 中文翻译; 船舶操纵; CC BY 4.0"))
    output.parent.mkdir(exist_ok=True)
    doc.save(output, garbage=4, deflate=True)
    doc.close()
    translated = fitz.open(output)
    report = {"source_sha256":hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
              "output":str(output.relative_to(ROOT)), "source_pages":len(original), "output_pages":len(translated),
              "translated_regions":len(layout), "min_effective_font_pt":min(j["effective_size"] for j in layout),
              "source_translation_regions":len(jobs),
              "image_checks":[], "protected_character_checks":[], "page_sizes_equal":True}
    if optimized:
        report["chinese_text_checks"] = []
    for p, page in enumerate(translated):
        report["page_sizes_equal"] &= original[p].rect == page.rect
        before, after = image_signature(original[p]), image_signature(page)
        report["image_checks"].append({"page":p+1,"source_images":len(before),"unchanged":before==after})
        present = {}
        for char in characters(page):
            present.setdefault(char["c"], []).append(char["origin"])
        missing = [(c,x,y) for c,x,y in protected[p]
                   if not any(abs(px-x)<.02 and abs(py-y)<.02 for px,py in present.get(c,[]))]
        report["protected_character_checks"].append({"page":p+1,"protected":len(protected[p]),"missing":missing})
        if optimized:
            chinese = lambda text: Counter(c for c in text if "\u3400" <= c <= "\u9fff")
            expected_text = "".join(markup(j["text"]) for j in jobs if j["page"] == p+1)
            if p == 0:
                expected_text += note
            before, after = chinese(expected_text), chinese(page.get_text())
            report["chinese_text_checks"].append({"page":p+1, "expected_characters":sum(before.values()),
                                                  "missing":dict(before-after), "extra":dict(after-before)})
    (HERE / (report_prefix + "layout_report.json")).write_text(json.dumps(layout, ensure_ascii=False, indent=2))
    (HERE / (report_prefix + "validation.json")).write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(json.dumps({k:v for k,v in report.items() if not isinstance(v,list)},ensure_ascii=False,indent=2))
    print("Images unchanged:",all(c["unchanged"] for c in report["image_checks"]))
    print("Protected characters missing:",sum(len(c["missing"]) for c in report["protected_character_checks"]))
    if any(not c["unchanged"] for c in report["image_checks"]) or any(c["missing"] for c in report["protected_character_checks"]):
        raise SystemExit("Preservation validation failed")
    if optimized and any(c["missing"] or c["extra"] for c in report["chinese_text_checks"]):
        raise SystemExit("Chinese text completeness validation failed")


if __name__ == "__main__":
    main()

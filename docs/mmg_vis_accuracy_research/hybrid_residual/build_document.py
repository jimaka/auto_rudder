#!/usr/bin/env python3
"""Export the hybrid MMG and sea-trial document with bounded, unbroken diagrams on A4 pages."""
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))
import md2pdf


def main():
    source = HERE.parent / "MMG深度学习残差修正与实船采集方案.md"
    html = md2pdf.md_to_html(str(source))
    # Keep captions attached to their figure, and code examples on one page.
    html = re.sub(
        r'(<pre><code class="language-mermaid">.*?</code></pre>)\s*(<p><em>图.*?</em></p>)',
        r'<div class="review-figure">\1\2</div>', html, flags=re.S)
    html = re.sub(
        r'(<p><img [^>]*></p>)\s*(<p><em>图.*?</em></p>)',
        r'<div class="review-figure">\1\2</div>', html, flags=re.S)
    css = """
    <style>
      pre.mermaid-block code {display:block; line-height:1; white-space:normal;}
      pre.mermaid-block svg {
        display:block; margin:auto; width:100%; height:auto;
        max-height:155mm; max-width:100%;
      }
      @media print {
        .review-figure, pre {break-inside:avoid; page-break-inside:avoid;}
        pre.mermaid-block {break-inside:avoid; page-break-inside:avoid;}
        pre.mermaid-block svg {max-height:150mm;}
        p {orphans:2; widows:2;}
      }
    </style>
    """
    html = html.replace("</head>", css + "</head>")
    html = html.replace("theme: 'default',",
                        "theme: 'default',\n"
                        "                flowchart: {nodeSpacing: 18, rankSpacing: 22, padding: 8},\n"
                        "                themeVariables: {fontSize: '14px'},")
    source.with_suffix(".html").write_text(html)
    destination = ROOT / "pdf_output/docs_mmg_vis_accuracy_research_MMG深度学习残差修正与实船采集方案.pdf"
    ok = md2pdf.html_to_pdf(html, str(destination))
    print(("Exported " if ok else "Failed ") + str(destination))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

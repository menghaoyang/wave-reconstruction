import os
from pathlib import Path
import sys

try:
    import fitz  # PyMuPDF
except ImportError as e:
    print("PyMuPDF (fitz) not installed. Please install with: pip install pymupdf", file=sys.stderr)
    raise


def extract_pdf_to_text(pdf_path: Path, out_txt: Path) -> None:
    if not pdf_path.exists():
        raise FileNotFoundError(f"PDF not found: {pdf_path}")

    out_txt.parent.mkdir(parents=True, exist_ok=True)

    with fitz.open(pdf_path) as doc:
        meta = doc.metadata or {}
        n_pages = doc.page_count
        with out_txt.open('w', encoding='utf-8') as f:
            # Write basic metadata header
            f.write("# PDF Text Extract\n")
            f.write(f"Source: {pdf_path}\n")
            if meta:
                f.write("Metadata:\n")
                for k, v in meta.items():
                    if v:
                        f.write(f"- {k}: {v}\n")
            f.write("\n\n")

            for i in range(n_pages):
                page = doc.load_page(i)
                text = page.get_text("text", sort=True)  # layout-aware text
                f.write(f"\n--- Page {i+1}/{n_pages} ---\n\n")
                if text and text.strip():
                    f.write(text)
                else:
                    f.write("[No extractable text on this page. It may be image-only or scanned.]\n")


if __name__ == "__main__":
    # Default paths (adjust as needed)
    workspace = Path(__file__).resolve().parents[1]
    pdf_default = workspace / "Wave characteristics analysis by LiDAR point clou.pdf"
    out_default = workspace / "extracted" / "wave_paper.txt"

    pdf_arg = Path(sys.argv[1]) if len(sys.argv) > 1 else pdf_default
    out_arg = Path(sys.argv[2]) if len(sys.argv) > 2 else out_default

    extract_pdf_to_text(pdf_arg, out_arg)
    print(f"Extracted text to: {out_arg}")
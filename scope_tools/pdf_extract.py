"""Extract text from the downloaded reference PDFs to plain-text sidecar files."""

from __future__ import annotations

from pathlib import Path

from pypdf import PdfReader


DOCS = Path(__file__).resolve().parent / "docs"


def main() -> None:
    for pdf_path in sorted(DOCS.glob("*.pdf")):
        text_path = pdf_path.with_suffix(".txt")
        reader = PdfReader(str(pdf_path))
        chunks = []
        for number, page in enumerate(reader.pages, start=1):
            text = page.extract_text() or ""
            chunks.append(f"\n===== PAGE {number} =====\n{text}\n")
        text_path.write_text("".join(chunks), encoding="utf-8")
        print(f"{pdf_path.name}: {len(reader.pages)} pages -> {text_path.name}")


if __name__ == "__main__":
    main()

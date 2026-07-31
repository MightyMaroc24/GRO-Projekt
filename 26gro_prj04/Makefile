# Makefile for generating PDF from README.md using Pandoc

MD = README.md
PDF = documentation.pdf

.PHONY: all clean

all: $(PDF)

$(PDF): $(MD)
	pandoc $(MD) \
		--pdf-engine=pdflatex \
		--variable mainfont="Times New Roman" \
		--variable fontsize=11pt \
		--variable geometry="margin=1in" \
		--variable header-includes="\
			\usepackage{fancyhdr} \
			\pagestyle{fancy} \
			\lhead{GRO Dokumentation} \
			\rhead{Sommersemester 2026} \
			\lfoot{Informationstechnik} \
			\rfoot{TH-Mannheim}" -o $(PDF)

clean:
	rm -f $(PDF)


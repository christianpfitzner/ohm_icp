# Build the handout: make (latexmk -pdf). TikZ figures in figures/, no external graphics.
LATEXMK := latexmk

icp.pdf: icp.tex $(wildcard figures/*.tikz figures/*.txt)
	$(LATEXMK) -pdf -interaction=nonstopmode icp.tex

# Solution repository only: the handout with the solutions of docs/solutions/ (icp.tex reads them only here)
solution: icp_solution.pdf

icp_solution.pdf: icp.tex $(wildcard solutions/*.tex figures/*.tikz figures/*.txt)
	$(LATEXMK) -pdf -interaction=nonstopmode -jobname=icp_solution -usepretex='\def\withsolution{}' icp.tex

.PHONY: log clean solution

log:
	@grep -nE "^!|Overfull \\\\hbox \(([1-9][0-9]|[0-9]+[0-9])pt|Undefined control|LaTeX Warning: (Reference|Citation)" icp.log || echo "log clean"

clean:
	-$(LATEXMK) -c icp.tex >/dev/null 2>&1
	-$(LATEXMK) -c -jobname=icp_solution icp.tex >/dev/null 2>&1

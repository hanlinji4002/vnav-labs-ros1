"""LDSO separates the columns of results.txt with a varying number of spaces; rewrite it as plain TUM."""
import sys

src, dst = sys.argv[1], sys.argv[2]
with open(src) as f, open(dst, "w") as g:
    for line in f:
        cols = line.split()
        if len(cols) == 8:          # t x y z qx qy qz qw
            g.write(" ".join(cols) + "\n")

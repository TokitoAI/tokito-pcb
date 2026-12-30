# KiCad CLI 10.0.8 ASCII STL, millimetres. Sum the upward horizontal facets.
$1 == "vertex" {
    i = vertices++ % 3
    x[i] = $2; y[i] = $3; z[i] = $4
    if (vertices == 1 || $2 < xmin) xmin = $2
    if (vertices == 1 || $2 > xmax) xmax = $2
    if (vertices == 1 || $3 < ymin) ymin = $3
    if (vertices == 1 || $3 > ymax) ymax = $3
    if (i == 2 && z[0] == z[1] && z[1] == z[2]) {
        cross = (x[1]-x[0]) * (y[2]-y[0]) - (x[2]-x[0]) * (y[1]-y[0])
        if (cross > 0) area += cross / 2
    }
}
END {
    if (vertices % 3 || area <= 0) exit 1
    printf "%.6f %.6f %.6f\n", xmax-xmin, ymax-ymin, area
}

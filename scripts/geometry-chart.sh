#!/usr/bin/env bash
# Print the README chart from the published reference run.
set -euo pipefail
cd "$(dirname "$0")/.."
export LC_ALL=C
jq -sr '
  def median: sort | .[2];
  group_by(.components)
  | if map(.[0].components) != [100,1000,10000]
       or any(.[]; length != 5)
       or any(.[][]; .models_emitted != .components or
          ([.parse_ns,.export_ns,.peak_rss_kib] | any(type != "number" or . <= 0)))
    then error("Expected five complete samples per board size") else . end
  | .[] | [.[0].components, (map(.parse_ns)|median)/1e6,
           (map(.export_ns)|median)/1e6, (map(.peak_rss_kib)|median)/1024] | @tsv
' docs/geometry-samples.jsonl | awk '
{
  for (i=1; i<=3; i++) {
    value[i,NR]=$(i+1)
    if ($(i+1)>maximum[i]) maximum[i]=$(i+1)
  }
}
END {
  if (NR!=3) exit 1
  print "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 900 288\" width=\"900\" height=\"288\" role=\"img\">"
  print "<title>Tokito PCB median performance by component count</title>"
  print "<rect width=\"900\" height=\"288\" rx=\"16\" fill=\"#101922\"/>"
  print "<g font-family=\"Arial, sans-serif\" font-size=\"18\" fill=\"#f4f7fa\">"
  split("100 1,000 10,000",size)
  split("#67b6ff #4de0bf #ffbe68",color)
  title[1]="Parse (ms)"; title[2]="GLB export (ms)"; title[3]="Peak RSS (MiB)"
  for (i=1; i<=3; i++) {
    printf "<g transform=\"translate(%d 0)\">\n", 26+300*(i-1)
    printf "<text y=\"40\" font-weight=\"bold\" font-size=\"21\" fill=\"%s\">%s</text>\n", color[i], title[i]
    for (j=1; j<=3; j++) {
      y=83+72*(j-1)
      printf "<text y=\"%d\" fill=\"#c5d1db\">%s parts</text>\n",y,size[j]
      printf "<text x=\"248\" y=\"%d\" text-anchor=\"end\" font-weight=\"bold\">%.*f</text>\n",y,i==3?1:2,value[i,j]
      printf "<rect y=\"%d\" width=\"248\" height=\"11\" rx=\"3\" fill=\"#2c3a47\"/>\n",y+13
      printf "<rect y=\"%d\" width=\"%.2f\" height=\"11\" rx=\"3\" fill=\"%s\"/>\n",y+13,248*value[i,j]/maximum[i],color[i]
    }
    print "</g>"
  }
  print "</g></svg>"
}'

"""PDF/HTML renderer for the recorded-trial report."""
import html
import textwrap
from pathlib import Path
import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/phase5_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.font_manager import FontProperties
OUT=Path(__file__).resolve().parents[1]
def table(headers, records):
    def cells(vals, tag):
        return '<tr>'+''.join(f'<{tag}>{html.escape(str(v))}</{tag}>' for v in vals)+'</tr>'
    return '<table>'+cells(headers,'th')+''.join(cells(r,'td') for r in records)+'</table>'

class Report:
    """Keep printable PDF and HTML content synchronized."""
    def __init__(self):
        self.blocks = []

    def heading(self, text): self.blocks.append(('heading', text))
    def paragraph(self, text): self.blocks.append(('paragraph', text))
    def tab(self, headers, data): self.blocks.append(('table', (headers, list(data))))
    def figure(self, path, caption): self.blocks.append(('figure', (path, caption)))

    def save(self):
        css = 'body{font:16px/1.65 system-ui;color:#15243a;max-width:1050px;margin:45px auto;padding:0 20px}h1,h2{line-height:1.2}h2{margin-top:36px}table{border-collapse:collapse;width:100%;font-size:14px;margin:20px 0}td,th{border:1px solid #ccd4dd;padding:8px;text-align:left}th{background:#eaf0f7}img{max-width:100%}figcaption{font-size:14px;color:#45566c}.notice{background:#fff1d6;padding:18px}@media print{body{font-size:11pt}tr,img{break-inside:avoid}}'
        body = '<!doctype html><html lang="en"><meta charset="utf-8"><title>SCE672 Phase 5: Five Recorded Trials</title><style>'+css+'</style>'
        body += '<h1>Mapping Three Tags Using Bearing and Range</h1><p>SCE672 · Phase 5 · Five recorded trials</p><p>Student name: Faisal Zahid &nbsp; Student ID: g202530490</p>'
        body += '<p class="notice"><strong>Data source:</strong> RoboMaster-Phase-5-master.zip supplied by the user. All five trial results are recomputed from its recorded CSV/JSON logs. No simulated trial data are included. Tape and setup measurements are attributed to the report included in the source archive.</p>'
        for kind, value in self.blocks:
            if kind == 'heading': body += '<h2>'+html.escape(value)+'</h2>'
            elif kind == 'paragraph': body += '<p>'+html.escape(value)+'</p>'
            elif kind == 'table': body += table(*value)
            else:
                path, cap = value
                body += f'<figure><img src="{path}" alt="{html.escape(cap)}"><figcaption>{html.escape(cap)}</figcaption></figure>'
        body += '<h2>Selected demonstration video</h2><video controls preload="metadata" style="width:100%;max-width:854px" src="media/WhatsApp%20Video%202026-12-07%20at%2019.31.27.mp4">Your browser does not support local video playback.</video><p>Supplied demonstration clip, approximately 8.02 seconds. This clip is separate from the recorded trial logs.</p>'
        (OUT/'report.html').write_text(body+'</html>')
        self.save_pdf()

    def save_pdf(self):
        with PdfPages(OUT/'report.pdf', metadata={'Title':'SCE672 Phase 5 — Five Recorded Trials',
                                                'Author':'Faisal Zahid (g202530490)'}) as pdf:
            page = 0
            fig = None
            y = 0
            def new_page():
                nonlocal page, fig, y
                if fig is not None:
                    pdf.savefig(fig); plt.close(fig)
                page += 1
                fig = plt.figure(figsize=(8.27, 11.69), facecolor='white')
                fig.text(.08, .957, 'SCE672 | PHASE 5', fontsize=10, weight='bold', color='#254c79')
                fig.text(.92, .957, 'FIVE RECORDED TRIALS', ha='right', fontsize=8, color='#69788a')
                fig.text(.08, .035, 'Source: supplied recorded logs; tape/setup details attributed to archive report.', fontsize=7, color='#69788a')
                fig.text(.92, .035, str(page), ha='right', fontsize=8)
                y = .905
            def text_block(text, size=10, bold=False, width=96):
                nonlocal y
                renderer = fig.canvas.get_renderer()
                font = FontProperties(size=size, weight='bold' if bold else 'normal')
                limit = .84*fig.get_figwidth()*fig.dpi
                lines, line = [], ''
                for word in text.split():
                    candidate = (line+' '+word).strip()
                    measured = renderer.get_text_width_height_descent(candidate, font, False)[0]
                    if measured > limit and line:
                        lines.append(line); line = word
                    else:
                        line = candidate
                if line: lines.append(line)
                height = (size*1.55)/842
                if len(lines)*height+.012 <= .83 and y-(len(lines)*height+.012) < .075:
                    new_page()
                for line in lines:
                    if y-height < .075: new_page()
                    fig.text(.08, y, line, fontsize=size, weight='bold' if bold else 'normal', va='top', color='#17263c')
                    y -= height
                y -= .012
            new_page()
            text_block('Mapping Three Tags Using Bearing and Range', 21, True, 47)
            text_block('Five recorded trials: bearing, ToF range and odometry', 13, False, 72)
            text_block('Faisal Zahid | Student ID: g202530490 | Updated 9 December 2026', 10)
            text_block('Data source: the user-supplied RoboMaster-Phase-5-master archive. All five results are recomputed from recorded logs. Tape references and setup measurements are taken from its accompanying report. No simulated trial data are used.', 11, True, 85)
            for kind, value in self.blocks:
                if kind == 'heading':
                    if y < .22: new_page()
                    y -= .012; text_block(value, 14, True, 72)
                elif kind == 'paragraph': text_block(value)
                elif kind == 'table':
                    headers, data = value
                    fontsize=8 if len(headers)>6 else 9
                    wrap_width = max(12, int(112/len(headers)))
                    wrapped = [[textwrap.fill(str(c), wrap_width, break_long_words=False) for c in row] for row in [headers]+data]
                    units = [max(c.count('\n')+1 for c in row) for row in wrapped]
                    row_heights = [.012+.017*n for n in units]
                    height = sum(row_heights)
                    if y-height < .075: new_page()
                    ax = fig.add_axes([.08, y-height, .84, height]); ax.axis('off')
                    tb = ax.table(cellText=wrapped[1:], colLabels=wrapped[0], cellLoc='left', bbox=[0,0,1,1])
                    tb.auto_set_font_size(False); tb.set_fontsize(fontsize)
                    for (r,c),cell in tb.get_celld().items():
                        cell.set_height(row_heights[r]/height)
                        cell.set_edgecolor('#d1dae5')
                        if r == 0: cell.set_facecolor('#eaf0f7'); cell.set_text_props(weight='bold')
                    y -= height+.02
                else:
                    path, caption = value
                    image = plt.imread(OUT/path)
                    height = min(.49, .84*(8.27/11.69)*image.shape[0]/image.shape[1])
                    if y-height-.07 < .075: new_page()
                    ax = fig.add_axes([.08, y-height, .84, height]); ax.imshow(image); ax.axis('off')
                    y -= height+.015; text_block(caption, 9, False, 108)
            if fig is not None: pdf.savefig(fig); plt.close(fig)

"""Read the source BOM without editing it; export an compact four-column A4 portrait print PDF."""
from pathlib import Path
from collections import OrderedDict
import json, hashlib, re
from xml.sax.saxutils import escape
import openpyxl
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.lib.styles import ParagraphStyle
from reportlab.platypus import SimpleDocTemplate, Paragraph, Table, TableStyle, Spacer, PageBreak, KeepTogether
from reportlab.pdfgen import canvas
from pypdf import PdfReader

ROOT=Path(__file__).resolve().parents[2]
BOM=ROOT.parent/'02_生产与采购/打板文件与BOM/BOM'
SOURCE=BOM/'GD32F303VET6_4Motor_Control_BOM_20261028.xlsx'
DEST=BOM/'GD32F303VET6_4Motor_Control_BOM_A4打印版_20261029.pdf'
QA=ROOT/'tmp/pdfs/bom_a4_20261029'
QA.mkdir(parents=True,exist_ok=True)
source_hash=hashlib.sha256(SOURCE.read_bytes()).hexdigest()
book=openpyxl.load_workbook(SOURCE,data_only=True,read_only=True)
groups=list(book['采购汇总'].iter_rows(min_row=7,values_only=True))
detail=list(book['逐件明细'].iter_rows(min_row=7,values_only=True))
assert len(groups)==70 and sum(r[2] for r in groups)==151
assert sum(r[2] for r in detail)==151 and len(detail)==276
purchased={r[0] for r in detail if r[2]}
assert {ref.strip() for r in groups for ref in r[0].split(',')}==purchased
pdfmetrics.registerFont(TTFont('YaHei','C:/Windows/Fonts/msyh.ttc',subfontIndex=0))
pdfmetrics.registerFont(TTFont('YaHeiBold','C:/Windows/Fonts/msyhbd.ttc',subfontIndex=0))
pdfmetrics.registerFontFamily('YaHei',normal='YaHei',bold='YaHeiBold',italic='YaHei',boldItalic='YaHeiBold')
BODY=ParagraphStyle('body',fontName='YaHei',fontSize=9,leading=11.5,wordWrap='CJK',splitLongWords=True,textColor=colors.HexColor('#20262b'))
SMALL=ParagraphStyle('small',parent=BODY,fontSize=8.4,leading=11.4)
HEADER=ParagraphStyle('header',parent=BODY,fontName='YaHeiBold',fontSize=9.2,leading=12.8)
TITLE=ParagraphStyle('section',parent=BODY,fontName='YaHeiBold',fontSize=12,leading=17,spaceAfter=7)
WIDTH,HEIGHT=A4

def p(value,style=BODY):
    text=escape(str(value if value is not None else '-'))
    # Wrapping opportunities for source footprint identifiers, without changing
    # their visible content. ReportLab CJK wrapping also handles long part IDs.
    return Paragraph(text.replace('\n','<br/>'),style)

def multi(lines,style=BODY):return p('\n'.join(str(x) for x in lines if x is not None and x!=''),style)

class PageNumbers(canvas.Canvas):
    def __init__(self,*args,**kwargs):super().__init__(*args,**kwargs);self.states=[]
    def showPage(self):self.states.append(dict(self.__dict__));self._startPage()
    def save(self):
        count=len(self.states)
        for state in self.states:
            self.__dict__.update(state)
            self.setFont('YaHei',8)
            self.setFillColor(colors.HexColor('#555555'))
            self.drawRightString(WIDTH-12*mm,8*mm,f'第 {self._pageNumber} 页 / 共 {count} 页')
            canvas.Canvas.showPage(self)
        canvas.Canvas.save(self)

def header(c,doc):
    c.saveState();c.setFillColor(colors.HexColor('#20262b'));c.setFont('YaHeiBold',12)
    c.drawString(12*mm,HEIGHT-13*mm,'GD32F303VET6 四路电机控制板 BOM')
    c.setFont('YaHei',8)
    c.drawString(12*mm,HEIGHT-19*mm,'V2.0    70类 / 单板151件    数据：2026-10-28    打印版：2026-10-29')
    c.setFont('YaHei',7.5);c.setFillColor(colors.HexColor('#555555'))
    c.drawString(12*mm,8*mm,'A4纵向 / 100%实际大小；封装取PCB封装名，省略库名前缀。')
    c.restoreState()

story=[]
headers=['位号','型号','封装','数量']
rows=[[p(h,HEADER) for h in headers]]
printed=[]
for r in groups:
    refs,val,qty,mpn,brand,pkg,footprint,lcsc,hq,spec,desc,notes=r
    # Annotated display values already contain the manufacturer's part number.
    model=val if not mpn or mpn==val or val.startswith(mpn+'（') else mpn+'（'+val+'）'
    package=footprint.split(':',1)[-1] if footprint else pkg or '-'
    printed.append((refs,model,package,qty))
    rows.append([p(refs),p(model),p(package),p(qty)])
table=Table(rows,colWidths=[v*mm for v in [49,64,57,16]],repeatRows=1,hAlign='LEFT')
table.setStyle(TableStyle([
    ('BACKGROUND',(0,0),(-1,0),colors.HexColor('#e8ecef')),('VALIGN',(0,0),(-1,-1),'TOP'),
    ('GRID',(0,0),(-1,-1),.35,colors.HexColor('#b4bcc2')),
    ('ROWBACKGROUNDS',(0,1),(-1,-1),[colors.white,colors.HexColor('#f7f8f9')]),
    ('LEFTPADDING',(0,0),(-1,-1),4),('RIGHTPADDING',(0,0),(-1,-1),4),
    ('TOPPADDING',(0,0),(-1,-1),3),('BOTTOMPADDING',(0,0),(-1,-1),3),
]))
story.append(table)
doc=SimpleDocTemplate(str(DEST),pagesize=A4,rightMargin=10*mm,leftMargin=10*mm,topMargin=24*mm,bottomMargin=14*mm,
                      title='GD32F303VET6 四路电机控制板 BOM A4打印版',author='Motor servo project')
doc.build(story,onFirstPage=header,onLaterPages=header,canvasmaker=PageNumbers)
assert hashlib.sha256(SOURCE.read_bytes()).hexdigest()==source_hash
reader=PdfReader(DEST)
texts=[page.extract_text() for page in reader.pages]
for page in reader.pages:
    assert abs(float(page.mediabox.width)-WIDTH)<.01 and abs(float(page.mediabox.height)-HEIGHT)<.01
flat=re.sub(r'\s+','',''.join(texts))
for refs,model,package,qty in printed:
    for ref in refs.split(','):assert ref.strip() in flat
    for value in [model,package]:assert re.sub(r'\s+','',str(value)) in flat,value
assert '附录' not in flat and '华秋料号' not in flat and '器件描述' not in flat
assert all(f'第{i+1}页/共{len(texts)}页' in re.sub(r'\s+','',text) for i,text in enumerate(texts))
assert len(reader.pages)<=2, f'Expected compact PDF, got {len(reader.pages)} pages'
verification={'source_sha256':source_hash,'source_unchanged':True,'A4_portrait_all_pages':True,'pages':len(reader.pages),
              'columns':['位号','型号','封装','数量'],'purchase_groups':70,'purchase_quantity':151,'no_excluded_appendix':True,
              'key_fields_present_in_extracted_text':True,'output':str(DEST)}
(QA/'verification.json').write_text(json.dumps(verification,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(verification,ensure_ascii=True))

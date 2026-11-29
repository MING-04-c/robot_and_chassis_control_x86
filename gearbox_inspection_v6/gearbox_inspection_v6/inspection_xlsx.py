"""Write inspection summaries, detailed notes and embedded photos as Excel."""
from datetime import datetime
from pathlib import Path
from tempfile import NamedTemporaryFile
from xml.etree import ElementTree as XML
import zipfile


HEADERS = ('检测编号', '变速箱型号', '检测时间', '状态', '综合判定', '平均膜厚（μm）', '归档文件')
WIDTHS = (28, 17, 23, 19, 24, 23, 47)
EPOCH = datetime(1899, 12, 30)
MAIN = 'http://schemas.openxmlformats.org/spreadsheetml/2006/main'
PACKAGE = 'http://schemas.openxmlformats.org/package/2006/relationships'
DOCUMENT = 'http://schemas.openxmlformats.org/officeDocument/2006/relationships'
DRAWING = 'http://schemas.openxmlformats.org/drawingml/2006/spreadsheetDrawing'
ART = 'http://schemas.openxmlformats.org/drawingml/2006/main'
EMU = 9525
INVALID_XML = {code: None for code in range(32) if code not in (9, 10, 13)}
for prefix, namespace in (('xdr', DRAWING), ('a', ART), ('r', DOCUMENT)):
    XML.register_namespace(prefix, namespace)

STYLES = f"""<styleSheet xmlns="{MAIN}">
  <numFmts count="1"><numFmt numFmtId="164" formatCode="yyyy-mm-dd hh:mm"/></numFmts>
  <fonts count="2">
    <font><sz val="11"/><name val="Microsoft YaHei"/></font>
    <font><b/><color rgb="FF15365D"/><sz val="11"/><name val="Microsoft YaHei"/></font>
  </fonts>
  <fills count="3">
    <fill><patternFill patternType="none"/></fill>
    <fill><patternFill patternType="gray125"/></fill>
    <fill><patternFill patternType="solid"><fgColor rgb="FFE6EFFA"/><bgColor indexed="64"/></patternFill></fill>
  </fills>
  <borders count="1"><border><left/><right/><top/><bottom/><diagonal/></border></borders>
  <cellStyleXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0"/></cellStyleXfs>
  <cellXfs count="5">
    <xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0"/>
    <xf numFmtId="0" fontId="1" fillId="2" borderId="0" xfId="0" applyFont="1" applyFill="1"/>
    <xf numFmtId="164" fontId="0" fillId="0" borderId="0" xfId="0" applyNumberFormat="1"/>
    <xf numFmtId="2" fontId="0" fillId="0" borderId="0" xfId="0" applyNumberFormat="1"/>
    <xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0" applyAlignment="1">
      <alignment wrapText="1" vertical="center"/>
    </xf>
  </cellXfs>
  <cellStyles count="1"><cellStyle name="Normal" xfId="0" builtinId="0"/></cellStyles>
</styleSheet>"""


def _xml(element):
    return XML.tostring(element, encoding='utf-8', xml_declaration=True)


def _sheet(widths, *, freeze_header=False):
    sheet = XML.Element('worksheet', xmlns=MAIN)
    if freeze_header:
        views = XML.SubElement(sheet, 'sheetViews')
        view = XML.SubElement(views, 'sheetView', workbookViewId='0')
        XML.SubElement(view, 'pane', ySplit='1', topLeftCell='A2', activePane='bottomLeft', state='frozen')
    cols = XML.SubElement(sheet, 'cols')
    for index, width in enumerate(widths, 1):
        XML.SubElement(cols, 'col', min=str(index), max=str(index), width=str(width), customWidth='1')
    return sheet, XML.SubElement(sheet, 'sheetData')


def _row(data, index, values, *, height=19, style=0):
    row = XML.SubElement(data, 'row', r=str(index), ht=str(height), customHeight='1')
    for column, value in zip('ABCDEFG', values):
        if value is None:
            continue
        cell = XML.SubElement(row, 'c', r=f'{column}{index}', s=str(style))
        if isinstance(value, datetime):
            cell.set('s', '2')
            XML.SubElement(cell, 'v').text = str((value.replace(tzinfo=None) - EPOCH).total_seconds() / 86400)
        elif isinstance(value, (int, float)):
            cell.set('s', '3')
            XML.SubElement(cell, 'v').text = str(value)
        else:
            cell.set('t', 'inlineStr')
            content = XML.SubElement(cell, 'is')
            XML.SubElement(content, 't', {'xml:space': 'preserve'}).text = str(value).translate(INVALID_XML)


def _worksheet(records):
    sheet, data = _sheet(WIDTHS, freeze_header=True)
    _row(data, 1, HEADERS, height=24, style=1)
    for index, values in enumerate(records, 2):
        _row(data, index, values)
    XML.SubElement(sheet, 'autoFilter', ref=f'A1:G{len(records)+1}')
    return _xml(sheet)


def _picture(drawing, index, row, column, title, width, height):
    anchor = XML.SubElement(drawing, f'{{{DRAWING}}}oneCellAnchor')
    origin = XML.SubElement(anchor, f'{{{DRAWING}}}from')
    for name, value in (('col', column), ('colOff', 6 * EMU), ('row', row-1), ('rowOff', 4 * EMU)):
        XML.SubElement(origin, f'{{{DRAWING}}}{name}').text = str(value)
    XML.SubElement(anchor, f'{{{DRAWING}}}ext', cx=str(width * EMU), cy=str(height * EMU))
    pic = XML.SubElement(anchor, f'{{{DRAWING}}}pic')
    props = XML.SubElement(pic, f'{{{DRAWING}}}nvPicPr')
    XML.SubElement(props, f'{{{DRAWING}}}cNvPr', id=str(index), name=title)
    XML.SubElement(props, f'{{{DRAWING}}}cNvPicPr')
    fill = XML.SubElement(pic, f'{{{DRAWING}}}blipFill')
    XML.SubElement(fill, f'{{{ART}}}blip', {f'{{{DOCUMENT}}}embed': f'rId{index}'})
    stretch = XML.SubElement(fill, f'{{{ART}}}stretch')
    XML.SubElement(stretch, f'{{{ART}}}fillRect')
    shape = XML.SubElement(pic, f'{{{DRAWING}}}spPr')
    rectangle = XML.SubElement(shape, f'{{{ART}}}prstGeom', prst='rect')
    XML.SubElement(rectangle, f'{{{ART}}}avLst')
    XML.SubElement(anchor, f'{{{DRAWING}}}clientData')


def _details(records):
    sheet, data = _sheet((54, 54))
    drawing = XML.Element(f'{{{DRAWING}}}wsDr')
    relationships = XML.Element('Relationships', xmlns=PACKAGE)
    entries = {}
    merged = []
    position = 1
    picture_index = 0

    def note(text, style=4, height=22):
        nonlocal position
        _row(data, position, (text,), height=height, style=style)
        merged.append(f'A{position}:B{position}')
        position += 1

    for summary, notes, images in records:
        identity, model, started, status, verdict, average, _ = summary
        note(f'{model}  ·  {identity}', style=1, height=27)
        started_text = started.strftime('%Y-%m-%d %H:%M') if isinstance(started, datetime) else started
        note(f'{started_text}   {status}   {verdict}')
        if average is not None:
            note(f'平均膜厚  {average:.6g} μm')
        for text in notes:
            lines = sum(max(1, (len(line)+44)//45) for line in str(text).splitlines())
            note(text, height=min(400, max(22, 15 * lines + 6)))
        if not images:
            note('本次没有可预览的归档图片。')
        for index in range(0, len(images), 2):
            pair = images[index:index+2]
            _row(data, position, tuple(photo[0] for photo in pair), style=1, height=23)
            position += 1
            _row(data, position, (), height=max(photo[3] for photo in pair) * .75 + 8)
            for column, (title, payload, width, height) in enumerate(pair):
                picture_index += 1
                _picture(drawing, picture_index, position, column, title, width, height)
                filename = f'image{picture_index}.jpg'
                XML.SubElement(relationships, 'Relationship', Id=f'rId{picture_index}',
                               Type=f'{DOCUMENT}/image', Target=f'../media/{filename}')
                entries[f'xl/media/{filename}'] = payload
            position += 1
        position += 1
    if merged:
        cells = XML.SubElement(sheet, 'mergeCells', count=str(len(merged)))
        for address in merged:
            XML.SubElement(cells, 'mergeCell', ref=address)
    if picture_index:
        XML.SubElement(sheet, 'drawing', {f'{{{DOCUMENT}}}id': 'rId1'})
        entries.update({
            'xl/worksheets/_rels/sheet2.xml.rels': f"""<Relationships xmlns="{PACKAGE}">
              <Relationship Id="rId1" Type="{DOCUMENT}/drawing" Target="../drawings/drawing1.xml"/>
            </Relationships>""",
            'xl/drawings/drawing1.xml': _xml(drawing),
            'xl/drawings/_rels/drawing1.xml.rels': _xml(relationships),
        })
    entries['xl/worksheets/sheet2.xml'] = _xml(sheet)
    return entries


def export_records(path, records, details=()):
    path = Path(path)
    pictures = _details(details)
    drawing_type = ('<Override PartName="/xl/drawings/drawing1.xml" '
                    'ContentType="application/vnd.openxmlformats-officedocument.drawing+xml"/>'
                    if 'xl/drawings/drawing1.xml' in pictures else '')
    entries = {
        '[Content_Types].xml': f"""<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
          <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
          <Default Extension="xml" ContentType="application/xml"/>
          <Default Extension="jpg" ContentType="image/jpeg"/>
          <Override PartName="/xl/workbook.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>
          <Override PartName="/xl/styles.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/>
          <Override PartName="/xl/worksheets/sheet1.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>
          <Override PartName="/xl/worksheets/sheet2.xml" ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>
          {drawing_type}
        </Types>""",
        '_rels/.rels': f"""<Relationships xmlns="{PACKAGE}">
          <Relationship Id="rId1" Type="{DOCUMENT}/officeDocument" Target="xl/workbook.xml"/>
        </Relationships>""",
        'xl/workbook.xml': f"""<workbook xmlns="{MAIN}" xmlns:r="{DOCUMENT}">
          <bookViews><workbookView/></bookViews>
          <sheets><sheet name="检测汇总" sheetId="1" r:id="rId1"/>
                  <sheet name="检测明细" sheetId="2" r:id="rId3"/></sheets>
        </workbook>""",
        'xl/_rels/workbook.xml.rels': f"""<Relationships xmlns="{PACKAGE}">
          <Relationship Id="rId1" Type="{DOCUMENT}/worksheet" Target="worksheets/sheet1.xml"/>
          <Relationship Id="rId2" Type="{DOCUMENT}/styles" Target="styles.xml"/>
          <Relationship Id="rId3" Type="{DOCUMENT}/worksheet" Target="worksheets/sheet2.xml"/>
        </Relationships>""",
        'xl/styles.xml': STYLES,
        'xl/worksheets/sheet1.xml': _worksheet(list(records)),
        **pictures,
    }
    with NamedTemporaryFile(dir=path.parent, suffix='.xlsx', delete=False) as handle:
        temporary = Path(handle.name)
    try:
        with zipfile.ZipFile(temporary, 'w', compression=zipfile.ZIP_DEFLATED) as workbook:
            for name, content in entries.items():
                workbook.writestr(name, content)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)

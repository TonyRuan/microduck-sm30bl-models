from rollout15 import *
def main():
    build('simple',4,0,0,3,0,0,0,True,False,2)
    build('B0',4,0,0,0,0,0,0,True,False,2)
    build('preload',0,0,0,3,0,0,0,False)
    build('bridge',4,0,0,0,0,0,0,False,False,2)
    build('reference',0,0,0,0,0,0,0,False)
    doc=ET.parse(base)
    for node in doc.findall('asset/mesh'):node.set('file',os.path.relpath(base.parent/node.get('file'),D/'scene'))
    doc.write(D/'scene/reference.xml',encoding='utf-8',xml_declaration=True)
if __name__=='__main__':
    main()
    batch([(tag,r,lag,20)for r,lag in [(1,0),(.85,0),(1,5),(1,10),(.9,5)]for tag in (['reference','preload','bridge','B0','simple']if (r,lag)==(1,0) else ['reference','simple','preload'])],'validation.json')

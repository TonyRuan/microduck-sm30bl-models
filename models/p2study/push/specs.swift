import Foundation
import PDFKit
let doc=PDFDocument(url:URL(fileURLWithPath:"../../sources/servo/SM-30BL-C001-A2.pdf"))!
for i in 0..<doc.pageCount{
let p=doc.page(at:i)!
print(i+1,(p.string ?? "").prefix(3000))
if [2,3,8].contains(i){
let img=p.thumbnail(of:NSSize(width:1300,height:1500),for:.mediaBox)
let b=NSBitmapImageRep(data:img.tiffRepresentation!)!.representation(using:.png,properties:[:])!
try b.write(to:URL(fileURLWithPath:"local_\(i+1).png"))
}}

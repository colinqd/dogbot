from PIL import Image
im = Image.open(r'D:\MyProg\DOGBOT\analysis\leg_motion_labeled_sheet.png')
crop = im.crop((0,0,900,1000))
crop.save(r'D:\MyProg\DOGBOT\analysis\_frame0.png')
print(im.size)

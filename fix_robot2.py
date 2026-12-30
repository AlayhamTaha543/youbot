import re, shutil
path = 'webots/worlds/webotsProject.wbt'
shutil.copy(path, path + '.bak')
text = open(path, newline='').read()
head, tail = text.split('DEF ROBOT_2 Youbot', 1)
tail, n1 = re.subn(r'(\n\s*translation )[^\r\n]+', r'\g<1>-0.012 0.42 0.252', tail, count=1)
tail, n2 = re.subn(r'(\n\s*rotation )[^\r\n]+', r'\g<1>0 0 1 1.5708', tail, count=1)
assert n1 == 1 and n2 == 1
open(path, 'w', newline='').write(head + 'DEF ROBOT_2 Youbot' + tail)
print('Robot 2 pose saved')

from checkfix import *
if __name__=='__main__':
 rows=json.load(open(sys.argv[1]))
 with Pool(2)as pool: pool.map(scorearg,[(v[0],0,0,i+int(sys.argv[2]))for i,v in enumerate(rows[:4])])

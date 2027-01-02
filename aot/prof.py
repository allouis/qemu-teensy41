import bisect,collections,sys
syms=[(int(l.split()[0],16),l.split()[2]) for l in open('syms.txt')]
addrs=[a for a,_ in syms]; c=collections.Counter(); tot=0
L=open('aot.prof').read().split(); b=int(L[0],16)
for l in L[1:]:
    pc=int(l,16)-b; i=bisect.bisect_right(addrs,pc)-1; c[syms[i][1] if i>=0 else '?']+=1; tot+=1
g=collections.Counter()
for n,v in c.items(): g['(all translated code)' if n[:5] in('aot_0','aot_6') else n]+=v
print('samples',tot)
for n,v in g.most_common(int(sys.argv[1]) if len(sys.argv)>1 else 22): print('%5.1f%% %s'%(100*v/tot,n))
print('top translated:',[(n,v) for n,v in c.most_common(60) if n[:5] in('aot_0','aot_6')][:8])

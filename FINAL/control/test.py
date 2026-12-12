idx = 0

for i in range(0, 40):
    if(i % 2 == 0):
        print(f"idx[{idx}] accesses \t {i} \t {i+1}")
        idx += 1
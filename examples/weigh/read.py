from led import *

for n in sys.argv[1:]:
    a = frames(n)
    print(n, [read(g) for g in a])
    Image.fromarray(np.vstack(a).astype("uint8")).resize((550, 645)).save(
        n + "scale.jpg"
    )

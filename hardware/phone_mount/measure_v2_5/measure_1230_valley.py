"""13（モーターのカバー）と14（2つ穴の台）の間の谷。12/29の真横の写真2枚（L, R）と真上の写真から、(Y,Z) の側面形を出す。単位は 1.02 倍する前の mm"""
from rays import at, tri, px
k = 1500/4032
L = lambda x, y: ((1040+x*.44)/k, (180+y*.44)/k)
R = lambda x, y: ((200+(x-826)*.44)/k, (130+y*.44)/k)
if __name__ == "__main__":
    PL = dict(cover_top=(155,290), slope_low=(232,385), foot=(232,465), block_front_top=(118,70), block_front_mid=(105,270), lip=(92,66), plate_rear=(488,178), col_rear_low=(322,450))
    PR = dict(cover_top=(1430,318), cover_front=(1648,318), slope_low=(1330,398), block_front_top=(1345,95), block_front_low=(1347,365), lip=(1366,85), plate_rear=(1068,172), col_rear_low=(1175,440), cover_front_low=(1642,485), brk_rear=(1462,275))
    for x in (-17.2, -15.8, -14): print("L X", x, {n: at("L", L(*u), "X", x)[1:].tolist() for n, u in PL.items()})
    for x in (14.5, 16, 17.3): print("R X", x, {n: at("R", R(*u), "X", x)[1:].tolist() for n, u in PR.items()})

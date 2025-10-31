import pandas as pd
turbtch = pd.read_csv("Turbotech.csv")
def params(alt):
    alt1 = int(alt/1000)
    alt2 = alt/1000 - alt1
    max_pow = turbtch['Max Power'][alt1] + (turbtch['Max Power'][alt1+1] - turbtch['Max Power'][alt1])*alt2
    sfc = turbtch['TSFC'][alt1] + (turbtch['TSFC'][alt1+1] - turbtch['TSFC'][alt1])*alt2
    return max_pow, sfc

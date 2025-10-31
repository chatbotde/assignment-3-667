import math

def atmosphere_conditions(altitude, temp_offset=0):
    # Constants
    T0 = 288.15  # Sea level standard temperature in Kelvin
    P0 = 101325  # Sea level standard pressure in Pascals
    #rho0 = 1.225  # Sea level standard density in kg/m^3
    a = -0.0065  # Temperature lapse rate in K/m (up to 11km)
    R = 287.05  # Specific gas constant for dry air in J/(kg*K)
    g = 9.80665  # Acceleration due to gravity in m/s^2
    gamma = 1.4  # Ratio of specific heats
    h_tropopause = 11000  # Tropopause altitude in meters

    # Temperature at altitude
    if altitude <= h_tropopause:  # Troposphere
        T = T0 + a * altitude + temp_offset
    else:  # Isothermal layer (above 11km)
        T = T0 + a * h_tropopause + temp_offset  # Temperature remains constant above 11km

    # Pressure at altitude
    if altitude <= h_tropopause:  # Troposphere
        P = P0 * (T / T0) ** (-g / (a * R))
    else:  # Above Troposphere (isothermal layer)
        P_tropopause = P0 * (T0 + a * h_tropopause) / T0 ** (-g / (a * R))
        P = P_tropopause * math.exp(-g * (altitude - h_tropopause) / (R * T))

    # Density at altitude
    rho = P / (R * T)

    # Speed of sound at altitude
    speed_of_sound = math.sqrt(gamma * R * T)

    return T, P, rho, speed_of_sound


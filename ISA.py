class Atmosphere:
    def __init__(self, altitude):
        self.altitude = altitude

    def temperature(self):
        return 288.15 - 0.0065 * self.altitude
    
    def pressure(self):
        return 101325 * (1 - 0.0065 * self.altitude / 288.15) ** 5.2561
    
    def density(self):
        R = 287.05
        return self.pressure() / (R * self.temperature())
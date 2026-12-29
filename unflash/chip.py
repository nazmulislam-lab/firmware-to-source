"""Register and pin names of the ATmega328P, the Uno's chip."""
REG8 = {
    0x23: "PINB", 0x24: "DDRB", 0x25: "PORTB", 0x26: "PINC", 0x27: "DDRC", 0x28: "PORTC", 0x29: "PIND", 0x2A: "DDRD", 0x2B: "PORTD",
    0x35: "TIFR0", 0x36: "TIFR1", 0x37: "TIFR2", 0x3B: "PCIFR", 0x3C: "EIFR", 0x3D: "EIMSK", 0x3E: "GPIOR0", 0x3F: "EECR", 0x40: "EEDR",
    0x41: "EEARL", 0x42: "EEARH", 0x43: "GTCCR", 0x44: "TCCR0A", 0x45: "TCCR0B", 0x46: "TCNT0", 0x47: "OCR0A", 0x48: "OCR0B", 0x4A: "GPIOR1",
    0x4B: "GPIOR2", 0x4C: "SPCR", 0x4D: "SPSR", 0x4E: "SPDR", 0x50: "ACSR", 0x53: "SMCR", 0x54: "MCUSR", 0x55: "MCUCR", 0x57: "SPMCSR",
    0x5F: "SREG", 0x60: "WDTCSR", 0x61: "CLKPR", 0x64: "PRR", 0x66: "OSCCAL", 0x68: "PCICR", 0x69: "EICRA", 0x6B: "PCMSK0", 0x6C: "PCMSK1",
    0x6D: "PCMSK2", 0x6E: "TIMSK0", 0x6F: "TIMSK1", 0x70: "TIMSK2", 0x78: "ADCL", 0x79: "ADCH", 0x7A: "ADCSRA", 0x7B: "ADCSRB", 0x7C: "ADMUX",
    0x7E: "DIDR0", 0x7F: "DIDR1", 0x80: "TCCR1A", 0x81: "TCCR1B", 0x82: "TCCR1C", 0x84: "TCNT1L", 0x85: "TCNT1H", 0x86: "ICR1L", 0x87: "ICR1H",
    0x88: "OCR1AL", 0x89: "OCR1AH", 0x8A: "OCR1BL", 0x8B: "OCR1BH", 0xB0: "TCCR2A", 0xB1: "TCCR2B", 0xB2: "TCNT2", 0xB3: "OCR2A", 0xB4: "OCR2B",
    0xB6: "ASSR", 0xB8: "TWBR", 0xB9: "TWSR", 0xBA: "TWAR", 0xBB: "TWDR", 0xBC: "TWCR", 0xBD: "TWAMR", 0xC0: "UCSR0A", 0xC1: "UCSR0B",
    0xC2: "UCSR0C", 0xC4: "UBRR0L", 0xC5: "UBRR0H", 0xC6: "UDR0"}
REG16 = {0x78: "ADC", 0x84: "TCNT1", 0x86: "ICR1", 0x88: "OCR1A", 0x8A: "OCR1B", 0xC4: "UBRR0", 0x41: "EEAR"}
# input register address -> first Arduino pin number; DDR is +1, PORT is +2
PORTS = {0x23: ("B", 8, 6), 0x26: ("C", 14, 6), 0x29: ("D", 0, 8)}


def pin_of(reg, bit):
    """(kind, arduino pin) for a port register address and bit number, or None."""
    for base, (_, first, n) in PORTS.items():
        if base <= reg <= base + 2 and bit < n:
            return ("pin", "ddr", "port")[reg - base], first + bit
    return None

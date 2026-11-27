# Sesli Komutlarla Hareket Eden Yangın Tespit Arabası

![Platform](https://img.shields.io/badge/platform-Raspberry%20Pi-C51A4A)
![Dil](https://img.shields.io/badge/dil-Python-3776AB)

Raspberry Pi tabanlı, **gaz ve alev sensörleriyle yangın tespiti yapan** ve **Türkçe sesli komutlarla hareket eden** robot araba. Alev algılandığında buzzer çalar, LCD'de uyarı gösterilir ve SMS bildirimi gönderilir.

[Proje videosu (YouTube)](https://www.youtube.com/watch?v=eqfT07fLhgw&list=LL&index=2)

## Özellikler

- **Gaz algılama:** MQ-2, MQ-9 ve MQ-135 sensörleri SPI üzerinden bir ADC ile okunur. Herhangi biri eşiği (`250`) aşarsa LCD'de gaz uyarısı gösterilir.
- **Alev algılama:** Alev sensörü tetiklendiğinde buzzer 2 saniye çalar ve Twilio ile SMS gönderilir. Aynı olay için tekrar SMS atılmaz.
- **LCD ekran:** 16x2 I²C LCD'de `Gaz: VAR/YOK` ve `Alev: VAR/YOK` durumu gösterilir.
- **Sesli kontrol:** Mikrofondan alınan Türkçe komutlar Google Speech Recognition ile metne çevrilip motorlara iletilir.
- **Eşzamanlı çalışma:** Sensör takibi ve sesli komut işleme iki ayrı thread'de paralel çalışır.

## Sistem mimarisi

```mermaid
flowchart LR
    MQ2[MQ-2] & MQ9[MQ-9] & MQ135[MQ-135] --> ADC[SPI ADC]
    ADC -->|SPI| PI((Raspberry Pi))
    FLAME[Alev sensörü] -->|GPIO 21| PI
    MIC[Mikrofon] --> PI
    PI -->|I²C| LCD[16x2 LCD]
    PI -->|GPIO 16| BUZ[Buzzer]
    PI -->|PWM + GPIO| DRV[Motor sürücü]
    PI --> GOOGLE[Google Speech API]
    PI --> TWILIO[Twilio SMS]
```

## Sesli komutlar

| Komut | Hareket |
|---|---|
| "ileri" | 2 sn ileri |
| "geri" | 2 sn geri |
| "sağa" / "sağ" | Sağa dönüş |
| "sola" / "sol" | Sola dönüş |
| "dön" | Kendi etrafında geri dönüş |

## Pin bağlantıları (BCM)

| Bileşen | Pin |
|---|---|
| MQ-9 / MQ-135 / MQ-2 | ADC kanal 0 / 1 / 2 (SPI0) |
| Alev sensörü | GPIO 21 (pull-up, aktif LOW) |
| Buzzer | GPIO 16 |
| LCD (PCF8574, adres `0x27`) | I²C |
| Motor ENA / ENB (PWM) | GPIO 12 / 13 |
| Motor IN1, IN2 / IN3, IN4 | GPIO 17, 18 / 22, 23 |

## Kurulum ve çalıştırma

1. `sudo raspi-config` ile **SPI** ve **I2C** arayüzlerini açın.
2. Bağımlılıkları kurun:
   ```bash
   pip3 install -r requirements.txt
   ```
3. `Fire_Detection_Car_Pi_Code.py` dosyasının başındaki Twilio bilgilerini doldurun (gerçek bilgilerinizi repoya göndermeyin).
4. Çalıştırın:
   ```bash
   python3 Fire-Detection_Car/Fire_Detection_Car_Pi_Code.py
   ```

Sesli komut ve SMS için internet bağlantısı gerekir.

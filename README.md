# 2627_Capteurs_Reseaux_MANSARD_NAVIZET

TP 1 CAPTEUR ET RESEAUX


Adresse du BMP280 : 0x76(7) selon que le pin SDO est connecté au GND ou à Vcc.

ID chip pour le BMP280 est dans le registre 0xD0 et l'ID se trouve en 0x58.

Pour le mode normal, le registre. Il faut lui donner la valeur 11 sur le registre 0xF4 sur les 2 premiers bits.

Pour l'échantillonnage de température et de pression sont également sur le registre 0xF4 sur, respectivement, les bits 2,3,4 et 5,6,7.

Pour les valeurs de pression, on peux les retrouver en 0xF7, pour le Most Significant Bit, en 0xF8 pour le Least le Most Significant Bit, et en 0xF9 sur les bits 4,5,6,7 pour le eXtended Least Significant Bit.

Pour les valeurs de température, on peux les retrouver en 0xFA, pour le Most Significant Bit, en 0xFB pour le Least le Most Significant Bit, et en 0xFC sur les bits 4,5,6,7 pour le eXtended Least Significant Bit.


Le code peux être retrouvé sur la data sheet page 45-46.


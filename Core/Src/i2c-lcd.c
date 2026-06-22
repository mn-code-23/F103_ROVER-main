#include "i2c-lcd.h"

extern I2C_HandleTypeDef hi2c1;  //

#define SLAVE_ADDRESS_LCD 0x4E  // ou 0x7E selon votre module (tester les deux)

void lcd_send_cmd(char cmd)
{
  char data_u, data_l;
  uint8_t data_t[4];
  data_u = (cmd & 0xf0);
  data_l = ((cmd << 4) & 0xf0);
  data_t[0] = data_u | 0x0C;  //en=1, rs=0
  data_t[1] = data_u | 0x08;  //en=0, rs=0
  data_t[2] = data_l | 0x0C;  //en=1, rs=0
  data_t[3] = data_l | 0x08;  //en=0, rs=0
  HAL_I2C_Master_Transmit(&hi2c1, SLAVE_ADDRESS_LCD, (uint8_t *)data_t, 4, 100);
}

void lcd_send_data(char data)
{
  char data_u, data_l;
  uint8_t data_t[4];
  data_u = (data & 0xf0);
  data_l = ((data << 4) & 0xf0);
  data_t[0] = data_u | 0x0D;  //en=1, rs=1
  data_t[1] = data_u | 0x09;  //en=0, rs=1
  data_t[2] = data_l | 0x0D;  //en=1, rs=1
  data_t[3] = data_l | 0x09;  //en=0, rs=1
  HAL_I2C_Master_Transmit(&hi2c1, SLAVE_ADDRESS_LCD, (uint8_t *)data_t, 4, 100);
}

void lcd_clear(void)
{
  lcd_send_cmd(0x01);
  HAL_Delay(2);
}

void lcd_put_cur(int row, int col)
{
  switch (row)
  {
    case 0:
      col |= 0x80;
      break;
    case 1:
      col |= 0xC0;
      break;
    case 2:
      col |= 0x94;  // Ligne 3 pour LCD 20x4
      break;
    case 3:
      col |= 0xD4;  // Ligne 4 pour LCD 20x4
      break;
  }
  lcd_send_cmd(col);
}

void lcd_clear_line(int row)
{
  lcd_put_cur(row, 0);
  for (int i = 0; i < 20; i++)
  {
    lcd_send_data(' ');
  }
  lcd_put_cur(row, 0);
}

void lcd_init(void)
{
  // 4 bit initialisation
  HAL_Delay(50);
  lcd_send_cmd(0x30);
  HAL_Delay(5);
  lcd_send_cmd(0x30);
  HAL_Delay(1);
  lcd_send_cmd(0x30);
  HAL_Delay(10);
  lcd_send_cmd(0x20);  // 4bit mode
  HAL_Delay(10);

  // Display initialisation
  lcd_send_cmd(0x28);  // Function set: 4 bit, 2 lines, 5x8
  HAL_Delay(1);
  lcd_send_cmd(0x08);  // Display off
  HAL_Delay(1);
  lcd_send_cmd(0x01);  // Clear display
  HAL_Delay(2);
  lcd_send_cmd(0x06);  // Entry mode
  HAL_Delay(1);
  lcd_send_cmd(0x0C);  // Display on, cursor off
  HAL_Delay(1);
}

void lcd_send_string(char *str)
{
  while (*str) lcd_send_data(*str++);
}

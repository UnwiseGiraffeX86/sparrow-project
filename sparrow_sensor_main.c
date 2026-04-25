/****************************************************************************
 * apps/examples/sparrow_sensor/sparrow_sensor_main.c
 *
 * Reads BME680 (temp, humidity, pressure, gas) and LTR308 (light)
 * sensors via uORB, displays on SSD1306 128x32 OLED, and POSTs
 * sensor data to a relay server over HTTP.
 ****************************************************************************/

#include <nuttx/config.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <nuttx/sensors/sensor.h>
#include <nuttx/sensors/bme680.h>
#include <nuttx/sensors/ioctl.h>
#include <nuttx/lcd/lcd_dev.h>
#include <nuttx/video/fb.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define LCD_DEV       "/dev/lcd0"
#define SENSOR_BARO   "/dev/uorb/sensor_baro0"
#define SENSOR_HUMI   "/dev/uorb/sensor_humi0"
#define SENSOR_GAS    "/dev/uorb/sensor_gas0"
#define SENSOR_LIGHT  "/dev/uorb/sensor_light0"

#define OLED_WIDTH    128
#define OLED_HEIGHT   32
#define OLED_STRIDE   (OLED_WIDTH / 8)

#define NUM_SENSORS   4
#define POLL_TIMEOUT  3000

#define IDX_BARO      0
#define IDX_HUMI      1
#define IDX_GAS       2
#define IDX_LIGHT     3

/* Relay server config - change these for your setup */

#define RELAY_HOST    "10.200.22.55"
#define RELAY_PORT    8089

/****************************************************************************
 * 5x7 Font Data (printable ASCII 0x20-0x7E)
 ****************************************************************************/

static const uint8_t g_font5x7[][5] =
{
  {0x00,0x00,0x00,0x00,0x00}, /* (space) */
  {0x00,0x00,0x5f,0x00,0x00}, /* ! */
  {0x00,0x07,0x00,0x07,0x00}, /* " */
  {0x14,0x7f,0x14,0x7f,0x14}, /* # */
  {0x24,0x2a,0x7f,0x2a,0x12}, /* $ */
  {0x23,0x13,0x08,0x64,0x62}, /* % */
  {0x36,0x49,0x55,0x22,0x50}, /* & */
  {0x00,0x05,0x03,0x00,0x00}, /* ' */
  {0x00,0x1c,0x22,0x41,0x00}, /* ( */
  {0x00,0x41,0x22,0x1c,0x00}, /* ) */
  {0x14,0x08,0x3e,0x08,0x14}, /* * */
  {0x08,0x08,0x3e,0x08,0x08}, /* + */
  {0x00,0x50,0x30,0x00,0x00}, /* , */
  {0x08,0x08,0x08,0x08,0x08}, /* - */
  {0x00,0x60,0x60,0x00,0x00}, /* . */
  {0x20,0x10,0x08,0x04,0x02}, /* / */
  {0x3e,0x51,0x49,0x45,0x3e}, /* 0 */
  {0x00,0x42,0x7f,0x40,0x00}, /* 1 */
  {0x42,0x61,0x51,0x49,0x46}, /* 2 */
  {0x21,0x41,0x45,0x4b,0x31}, /* 3 */
  {0x18,0x14,0x12,0x7f,0x10}, /* 4 */
  {0x27,0x45,0x45,0x45,0x39}, /* 5 */
  {0x3c,0x4a,0x49,0x49,0x30}, /* 6 */
  {0x01,0x71,0x09,0x05,0x03}, /* 7 */
  {0x36,0x49,0x49,0x49,0x36}, /* 8 */
  {0x06,0x49,0x49,0x29,0x1e}, /* 9 */
  {0x00,0x36,0x36,0x00,0x00}, /* : */
  {0x00,0x56,0x36,0x00,0x00}, /* ; */
  {0x08,0x14,0x22,0x41,0x00}, /* < */
  {0x14,0x14,0x14,0x14,0x14}, /* = */
  {0x00,0x41,0x22,0x14,0x08}, /* > */
  {0x02,0x01,0x51,0x09,0x06}, /* ? */
  {0x32,0x49,0x79,0x41,0x3e}, /* @ */
  {0x7e,0x11,0x11,0x11,0x7e}, /* A */
  {0x7f,0x49,0x49,0x49,0x36}, /* B */
  {0x3e,0x41,0x41,0x41,0x22}, /* C */
  {0x7f,0x41,0x41,0x22,0x1c}, /* D */
  {0x7f,0x49,0x49,0x49,0x41}, /* E */
  {0x7f,0x09,0x09,0x09,0x01}, /* F */
  {0x3e,0x41,0x49,0x49,0x7a}, /* G */
  {0x7f,0x08,0x08,0x08,0x7f}, /* H */
  {0x00,0x41,0x7f,0x41,0x00}, /* I */
  {0x20,0x40,0x41,0x3f,0x01}, /* J */
  {0x7f,0x08,0x14,0x22,0x41}, /* K */
  {0x7f,0x40,0x40,0x40,0x40}, /* L */
  {0x7f,0x02,0x0c,0x02,0x7f}, /* M */
  {0x7f,0x04,0x08,0x10,0x7f}, /* N */
  {0x3e,0x41,0x41,0x41,0x3e}, /* O */
  {0x7f,0x09,0x09,0x09,0x06}, /* P */
  {0x3e,0x41,0x51,0x21,0x5e}, /* Q */
  {0x7f,0x09,0x19,0x29,0x46}, /* R */
  {0x46,0x49,0x49,0x49,0x31}, /* S */
  {0x01,0x01,0x7f,0x01,0x01}, /* T */
  {0x3f,0x40,0x40,0x40,0x3f}, /* U */
  {0x1f,0x20,0x40,0x20,0x1f}, /* V */
  {0x3f,0x40,0x38,0x40,0x3f}, /* W */
  {0x63,0x14,0x08,0x14,0x63}, /* X */
  {0x07,0x08,0x70,0x08,0x07}, /* Y */
  {0x61,0x51,0x49,0x45,0x43}, /* Z */
  {0x00,0x7f,0x41,0x41,0x00}, /* [ */
  {0x02,0x04,0x08,0x10,0x20}, /* \ */
  {0x00,0x41,0x41,0x7f,0x00}, /* ] */
  {0x04,0x02,0x01,0x02,0x04}, /* ^ */
  {0x40,0x40,0x40,0x40,0x40}, /* _ */
  {0x00,0x01,0x02,0x04,0x00}, /* ` */
  {0x20,0x54,0x54,0x54,0x78}, /* a */
  {0x7f,0x48,0x44,0x44,0x38}, /* b */
  {0x38,0x44,0x44,0x44,0x20}, /* c */
  {0x38,0x44,0x44,0x48,0x7f}, /* d */
  {0x38,0x54,0x54,0x54,0x18}, /* e */
  {0x08,0x7e,0x09,0x01,0x02}, /* f */
  {0x0c,0x52,0x52,0x52,0x3e}, /* g */
  {0x7f,0x08,0x04,0x04,0x78}, /* h */
  {0x00,0x44,0x7d,0x40,0x00}, /* i */
  {0x20,0x40,0x44,0x3d,0x00}, /* j */
  {0x7f,0x10,0x28,0x44,0x00}, /* k */
  {0x00,0x41,0x7f,0x40,0x00}, /* l */
  {0x7c,0x04,0x18,0x04,0x78}, /* m */
  {0x7c,0x08,0x04,0x04,0x78}, /* n */
  {0x38,0x44,0x44,0x44,0x38}, /* o */
  {0x7c,0x14,0x14,0x14,0x08}, /* p */
  {0x08,0x14,0x14,0x18,0x7c}, /* q */
  {0x7c,0x08,0x04,0x04,0x08}, /* r */
  {0x48,0x54,0x54,0x54,0x20}, /* s */
  {0x04,0x3f,0x44,0x40,0x20}, /* t */
  {0x3c,0x40,0x40,0x20,0x7c}, /* u */
  {0x1c,0x20,0x40,0x20,0x1c}, /* v */
  {0x3c,0x40,0x30,0x40,0x3c}, /* w */
  {0x44,0x28,0x10,0x28,0x44}, /* x */
  {0x0c,0x50,0x50,0x50,0x3c}, /* y */
  {0x44,0x64,0x54,0x4c,0x44}, /* z */
  {0x00,0x08,0x36,0x41,0x00}, /* { */
  {0x00,0x00,0x7f,0x00,0x00}, /* | */
  {0x00,0x41,0x36,0x08,0x00}, /* } */
  {0x10,0x08,0x08,0x10,0x08}, /* ~ */
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static uint8_t g_framebuffer[OLED_HEIGHT * OLED_STRIDE];

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void fb_clear(void)
{
  memset(g_framebuffer, 0, sizeof(g_framebuffer));
}

static void fb_set_pixel(int x, int y, int on)
{
  if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT)
    {
      return;
    }

  int byte_idx = y * OLED_STRIDE + (x / 8);
  uint8_t mask = 1 << (7 - (x % 8));

  if (on)
    {
      g_framebuffer[byte_idx] |= mask;
    }
  else
    {
      g_framebuffer[byte_idx] &= ~mask;
    }
}

static void fb_draw_char(int x, int y, char c)
{
  int ci;
  int cx;
  int cy;
  const uint8_t *glyph;

  if (c < 0x20 || c > 0x7e)
    {
      c = '?';
    }

  ci = c - 0x20;
  glyph = g_font5x7[ci];

  for (cx = 0; cx < 5; cx++)
    {
      uint8_t col = glyph[cx];
      for (cy = 0; cy < 7; cy++)
        {
          if (col & (1 << cy))
            {
              fb_set_pixel(x + cx, y + cy, 1);
            }
        }
    }
}

static void fb_draw_string(int x, int y, const char *str)
{
  while (*str)
    {
      fb_draw_char(x, y, *str);
      x += 6;
      str++;
    }
}

static int lcd_flush(int lcd_fd)
{
  struct lcddev_area_s area;

  area.row_start = 0;
  area.row_end   = OLED_HEIGHT - 1;
  area.col_start = 0;
  area.col_end   = OLED_WIDTH - 1;
  area.stride    = OLED_STRIDE;
  area.data      = g_framebuffer;

  return ioctl(lcd_fd, LCDDEVIO_PUTAREA, (unsigned long)&area);
}

/****************************************************************************
 * HTTP POST via raw socket (no TLS needed for relay)
 ****************************************************************************/

static int http_post_sensor_data(float temp, float hum, float press,
                                  float gas, float lux)
{
  int sockfd;
  struct sockaddr_in server;
  char body[256];
  char request[512];
  int body_len;
  int req_len;
  ssize_t sent;
  char response[128];

  /* Build JSON body */

  body_len = snprintf(body, sizeof(body),
    "{\"device_id\":\"sparrow-v2\","
    "\"temperature\":%.1f,"
    "\"humidity\":%.0f,"
    "\"pressure\":%.1f,"
    "\"gas_resistance\":%.1f,"
    "\"lux\":%.1f}",
    (double)temp, (double)hum, (double)press,
    (double)gas, (double)lux);

  /* Build HTTP request */

  req_len = snprintf(request, sizeof(request),
    "POST /sensor HTTP/1.0\r\n"
    "Host: %s:%d\r\n"
    "Content-Type: application/json\r\n"
    "Content-Length: %d\r\n"
    "Connection: close\r\n"
    "\r\n"
    "%s",
    RELAY_HOST, RELAY_PORT, body_len, body);

  /* Create socket */

  sockfd = socket(AF_INET, SOCK_STREAM, 0);
  if (sockfd < 0)
    {
      return -errno;
    }

  /* Connect to relay server */

  memset(&server, 0, sizeof(server));
  server.sin_family = AF_INET;
  server.sin_port = htons(RELAY_PORT);
  inet_pton(AF_INET, RELAY_HOST, &server.sin_addr);

  if (connect(sockfd, (struct sockaddr *)&server, sizeof(server)) < 0)
    {
      close(sockfd);
      return -errno;
    }

  /* Send request */

  sent = send(sockfd, request, req_len, 0);
  if (sent < 0)
    {
      close(sockfd);
      return -errno;
    }

  /* Read response (just drain it) */

  recv(sockfd, response, sizeof(response) - 1, 0);

  close(sockfd);
  return 0;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

int main(int argc, FAR char *argv[])
{
  int lcd_fd;
  int sensor_fds[NUM_SENSORS];
  struct pollfd fds[NUM_SENSORS];
  int ret;
  int i;
  int post_counter = 0;
  char line[22];

  static const char *sensor_paths[NUM_SENSORS] =
  {
    SENSOR_BARO,
    SENSOR_HUMI,
    SENSOR_GAS,
    SENSOR_LIGHT
  };

  struct sensor_baro  baro;
  struct sensor_humi  humi;
  struct sensor_gas   gas;
  struct sensor_light light;

  float temperature = 0.0f;
  float humidity    = 0.0f;
  float pressure    = 0.0f;
  float gas_res     = 0.0f;
  float lux         = 0.0f;

  printf("Sparrow Sensor Monitor starting...\n");
  printf("Relay target: %s:%d\n", RELAY_HOST, RELAY_PORT);

  /* Open LCD device */

  lcd_fd = open(LCD_DEV, O_RDWR);
  if (lcd_fd < 0)
    {
      fprintf(stderr, "ERROR: Failed to open %s: %d\n", LCD_DEV, errno);
      return EXIT_FAILURE;
    }

  ioctl(lcd_fd, LCDDEVIO_SETPOWER, 1);

  /* Open all sensor devices - keep them open to activate */

  for (i = 0; i < NUM_SENSORS; i++)
    {
      sensor_fds[i] = open(sensor_paths[i], O_RDONLY);
      if (sensor_fds[i] < 0)
        {
          fprintf(stderr, "WARN: Failed to open %s: %d\n",
                  sensor_paths[i], errno);
        }
      else
        {
          printf("Opened %s (fd=%d)\n", sensor_paths[i], sensor_fds[i]);
        }
    }

  /* Calibrate BME680 */

  if (sensor_fds[IDX_BARO] >= 0)
    {
      struct bme680_config_s cal;
      memset(&cal, 0, sizeof(cal));

      cal.temp_os         = BME680_OS_2X;
      cal.press_os        = BME680_OS_16X;
      cal.hum_os          = BME680_OS_1X;
      cal.filter_coef     = BME680_FILTER_COEF3;
      cal.target_temp     = 300;
      cal.heater_duration = 100;
      cal.nb_conv         = 0;
      cal.amb_temp        = 25;

      ret = ioctl(sensor_fds[IDX_BARO], SNIOC_CALIBRATE,
                  (unsigned long)&cal);
      if (ret < 0)
        {
          fprintf(stderr, "WARN: BME680 calibrate failed: %d\n", errno);
        }
      else
        {
          printf("BME680 calibrated successfully\n");
        }
    }

  printf("Waiting for sensor data...\n");

  /* Main loop */

  for (; ; )
    {
      /* Set up poll for all open sensor fds */

      memset(fds, 0, sizeof(fds));
      for (i = 0; i < NUM_SENSORS; i++)
        {
          fds[i].fd = sensor_fds[i];
          fds[i].events = POLLIN;
        }

      ret = poll(fds, NUM_SENSORS, POLL_TIMEOUT);
      if (ret < 0)
        {
          fprintf(stderr, "ERROR: poll failed: %d\n", errno);
          usleep(1000000);
          continue;
        }

      /* Read any sensor that has data ready */

      if (fds[IDX_BARO].revents & POLLIN)
        {
          ret = read(sensor_fds[IDX_BARO], &baro, sizeof(baro));
          if (ret == sizeof(baro))
            {
              pressure    = baro.pressure;
              temperature = baro.temperature;
            }
        }

      if (fds[IDX_HUMI].revents & POLLIN)
        {
          ret = read(sensor_fds[IDX_HUMI], &humi, sizeof(humi));
          if (ret == sizeof(humi))
            {
              humidity = humi.humidity;
            }
        }

      if (fds[IDX_GAS].revents & POLLIN)
        {
          ret = read(sensor_fds[IDX_GAS], &gas, sizeof(gas));
          if (ret == sizeof(gas))
            {
              gas_res = gas.gas_resistance;
            }
        }

      if (fds[IDX_LIGHT].revents & POLLIN)
        {
          ret = read(sensor_fds[IDX_LIGHT], &light, sizeof(light));
          if (ret == sizeof(light))
            {
              lux = light.light;
            }
        }

      /* Draw to framebuffer */

      fb_clear();

      snprintf(line, sizeof(line), "%.1fC  %.0f%%RH",
               (double)temperature, (double)humidity);
      fb_draw_string(0, 0, line);

      snprintf(line, sizeof(line), "%.1f hPa",
               (double)pressure);
      fb_draw_string(0, 8, line);

      snprintf(line, sizeof(line), "Gas:%.1fkOhm",
               (double)gas_res);
      fb_draw_string(0, 16, line);

      snprintf(line, sizeof(line), "Lux:%.1f",
               (double)lux);
      fb_draw_string(0, 24, line);

      lcd_flush(lcd_fd);

      /* Print to console */

      printf("T:%.1fC H:%.0f%% P:%.1fhPa G:%.1fkOhm L:%.1flux\n",
             (double)temperature, (double)humidity,
             (double)pressure, (double)gas_res, (double)lux);

      /* POST to relay every 5th reading (~15 seconds) */

      post_counter++;
      if (post_counter >= 5)
        {
          ret = http_post_sensor_data(temperature, humidity, pressure,
                                       gas_res, lux);
          if (ret < 0)
            {
              printf("HTTP POST failed: %d\n", ret);
            }
          else
            {
              printf("HTTP POST ok\n");
            }

          post_counter = 0;
        }
    }

  for (i = 0; i < NUM_SENSORS; i++)
    {
      if (sensor_fds[i] >= 0)
        {
          close(sensor_fds[i]);
        }
    }

  close(lcd_fd);
  return 0;
}

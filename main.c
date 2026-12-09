/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Reseau CAN 500 kbit/s a 3 noeuds STM32 - FreeRTOS (CMSIS-RTOS v2)
  *
  *   NODE_MOTOR   : calculateur moteur  - L298N + encodeur + regulateur PI (TIM2/TIM3)
  *   NODE_SENSORS : calculateur capteurs - potentiometre (consigne) + bouton (sens)
  *                                         + VL53L0X (distance) + LSM6DSL (accelerometre)
  *   NODE_DISPLAY : combine LCD          - LCD 16x2 (I2C3) + LED d'alerte + log PuTTY
  *
  *   Un seul fichier pour les 3 cartes : changer NODE_ROLE avant de compiler/flasher.
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>          /* abs() */
#include "cmsis_os.h"        /* FreeRTOS (CMSIS-RTOS v2) */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* trame CAN recue, copiee par l'interruption dans la file d'attente */
typedef struct
{
    uint16_t id;
    uint8_t  dlc;
    uint8_t  d[8];
} CanMsg_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---------------- ROLE DE LA CARTE (un seul role par carte) ---------------- */
#define NODE_MOTOR      1   /* calculateur moteur  : L298N + encodeur + regulateur PI            */
#define NODE_SENSORS    2   /* calculateur capteurs : potentiometre + bouton + VL53L0X + LSM6DSL */
#define NODE_DISPLAY    3   /* combine LCD          : affichage + alertes                        */
#define NODE_ROLE       NODE_MOTOR   /* <<< A CHANGER avant de compiler et flasher chaque carte */

#if   NODE_ROLE == NODE_MOTOR
#define ROLE_NAME "MOTEUR"
#elif NODE_ROLE == NODE_SENSORS
#define ROLE_NAME "CAPTEURS"
#elif NODE_ROLE == NODE_DISPLAY
#define ROLE_NAME "AFFICHEUR"
#else
#error "NODE_ROLE doit valoir NODE_MOTOR, NODE_SENSORS ou NODE_DISPLAY"
#endif

/* ---------------- Trames CAN (identifiants standard 11 bits) ---------------- */
#define ID_CMD          0x100   /* capteurs -> moteur + afficheur : consigne [duty %, sens 1=AV 0=AR]      */
#define ID_SPEED        0x200   /* moteur   -> capteurs + afficheur : vitesse mesuree (int16, tr/min)      */
#define ID_DIST         0x300   /* capteurs -> moteur + afficheur : distance mm (0xFFFF = pas de mesure) + obstacle */
#define ID_ACC          0x400   /* capteurs -> moteur + afficheur : accelero X,Y,Z (mg) + flags + securite */

/* ---------------- Peripheriques / affichage ---------------- */
#define LCD_I2C_ADDR   (0x27 << 1)    /* adresse 0x27 ; si ecran muet essayer (0x3F << 1) */
#define LCD_PAGE_MS     3000    /* duree de chaque page du LCD */
#define SHOCK_HOLD_MS   2000    /* "CHOC" reste affiche 2 s */
#define RPM_ALERTE      100     /* afficheur : LED2 allumee si |vitesse| >= ce seuil */

/* ---------------- Moteur ---------------- */
#define DUTY_MAX        70      /* rapport cyclique maximal (%)  */
#define DUTY_MIN        30      /* vitesse minimale quand le potentiometre est actif */
#define POT_START       120     /* sur 4095 : le moteur demarre au dessus de cette valeur */
#define POT_STOP        60      /* le moteur s'arrete en dessous (hysteresis) */
#define PAUSE_SENS_MS   400     /* arret court (ms) quand on change de sens avec le bouton */
#define CMD_TIMEOUT_MS  1000    /* arret moteur si plus de consigne (ms) */

#define MOTOR_PPR       11.0f   /* impulsions par tour MOTEUR et par phase   */
#define GEAR_RATIO      34.0f   /* rapport de reduction (34, 46, 90...)      */

/* ---------------- Regulateur PI de vitesse (noeud moteur) ---------------- */
#define USE_PI          1       /* 1 = boucle fermee (PI sur la vitesse mesuree), 0 = boucle ouverte (duty = consigne) */
#define PI_PERIOD_MS    50      /* periode de la boucle de regulation (ms) */
#define SPEED_TX_DIV    4       /* trame vitesse envoyee toutes les 4 boucles = 200 ms */
#define RPM_MAX         200.0f  /* vitesse visee quand le potentiometre est au maximum (DUTY_MAX).
                                   A MESURER sur ton moteur : doit etre atteignable a DUTY_MAX en charge */
#define PI_KP           0.30f   /* gain proportionnel (% de duty par tr/min d'erreur) - valeur de depart */
#define PI_KI           2.00f   /* gain integral (% de duty par tr/min.s)             - valeur de depart */
#define PI_LOG          1       /* 1 = ligne CSV sur PuTTY toutes les 200 ms (t;consigne;vitesse;duty;sens) */

/* ---------------- Capteur de distance VL53L0X ---------------- */
#define DIST_PERIOD_MS  300     /* periode de mesure de distance (ms) */
#define DIST_TIMEOUT_MS 1000    /* afficheur : affiche --- si plus de distance recue */
#define OBSTACLE_STOP   1       /* 1 = le moteur s'arrete en AVANT si obstacle proche */
#define OBSTACLE_MM     150     /* STOP si distance < ce seuil (mm) */
#define OBSTACLE_CLEAR_MM 200   /* le moteur peut repartir si distance > ce seuil (mm) */
#define OBSTACLE_CONFIRM 2      /* nb de mesures proches de suite avant d'arreter (anti fausse mesure) */
#define OBSTACLE_FREE_N  5      /* nb de "pas de mesure" de suite avant de considerer la voie libre */

/* ---------------- Accelerometre LSM6DSL ---------------- */
#define I2C_TO_MS       10      /* timeout I2C2 (ms) : court pour ne pas bloquer la boucle si le bus plante */
#define LSM_ADDR        0xD4    /* LSM6DSL (8 bits) ; si WHO_AM_I echoue, essayer 0xD6 */
#define ACC_PERIOD_MS   100
#define ACC_TIMEOUT_MS  1000    /* afficheur : affiche --- si plus de donnees */
#define ACC_TILT_MG     500     /* inclinaison si |X| ou |Y| > 500 mg (~30 deg) */
#define ACC_SHOCK_MG2   2250000L /* choc si |a|^2 > (1500 mg)^2 */
#define ACC_STOP        1       /* 1 = le moteur s'arrete sur choc ou inclinaison */
#define ACC_TILT_CLEAR_MG 400   /* fin d'inclinaison si |X| et |Y| < ce seuil (hysteresis) */
#define ACC_CONFIRM     3       /* nb de mesures inclinees de suite avant d'arreter (3 x 100 ms) */

/* ---------------- Supervision de la liaison (afficheur) ---------------- */
#define LINK_TIMEOUT_MS  1500   /* plus de consigne recue depuis ce delai : "Liaison perdue" */
#define SPEED_TIMEOUT_MS 1000   /* plus de vitesse recue depuis ce delai : affiche --- */

/* ---------------- FreeRTOS ---------------- */
#define FLAG_REFRESH    0x01U   /* force le rafraichissement du LCD (afficheur) */
#define CAN_QUEUE_LEN   16      /* trames CAN en attente de traitement */
#define STACK_PRINTF    4096    /* pile (octets) des taches qui utilisent printf */
#define STACK_LIGHT     1024    /* pile (octets) des taches sans printf */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

CAN_HandleTypeDef hcan1;

I2C_HandleTypeDef hi2c2;
I2C_HandleTypeDef hi2c3;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
/* --- consigne recue par CAN (noeuds moteur et afficheur) --- */
volatile uint8_t  cmd_duty = 0;        /* 0 ou DUTY_MIN..DUTY_MAX (%) */
volatile uint8_t  cmd_dir  = 1;        /* 1 = avant, 0 = arriere */
volatile uint32_t cmd_tick = 0;        /* instant de la derniere consigne recue */
volatile uint8_t  cmd_seen = 0;        /* 1 des qu'une consigne a ete recue */

/* --- vitesse recue par CAN (noeuds capteurs et afficheur) --- */
volatile int16_t  rpm_rx      = 0;
volatile uint32_t rpm_rx_tick = 0;

/* --- distance (calculee par le noeud capteurs, recue par moteur et afficheur) --- */
volatile uint16_t dist_mm      = 0xFFFF;   /* 0xFFFF = hors portee ou erreur */
volatile uint32_t dist_rx_tick = 0;
volatile uint8_t  obstacle     = 0;        /* 1 = obstacle devant : moteur bloque en AVANT */
uint16_t vl_raw = 0;                       /* valeur brute lue sur le capteur */
uint8_t  vl_err = 0;                       /* 0 = OK, 1 = timeout demarrage, 2 = timeout mesure, 3 = erreur I2C */

/* --- accelerometre --- */
volatile int16_t  acc_x = 0, acc_y = 0, acc_z = 0;   /* en mg (recus par CAN) */
volatile uint8_t  acc_flags = 0;                     /* bit0 = incline, bit1 = choc */
volatile uint8_t  acc_valid = 0;
volatile uint32_t acc_rx_tick = 0;
volatile uint32_t shock_tick = 0;
volatile uint8_t  acc_stop = 0;                      /* recu par CAN : 0 = OK, 1 = STOP inclinaison, 2 = STOP choc */
uint8_t  lsm_ok = 0;                                 /* noeud capteurs : accelerometre initialise */
volatile uint8_t  safety = 0;                        /* noeud capteurs : etat de securite calcule (envoye dans ID_ACC) */

/* --- noeud capteurs : etat de la consigne --- */
volatile uint8_t   g_sens = 1;          /* 1 = avant, 0 = arriere */
volatile uint8_t   g_duty = 0;          /* consigne envoyee        */
volatile uint16_t  g_pot_raw = 0;

/* --- objets FreeRTOS --- */
osMutexId_t        uart_mutex = NULL;   /* printf (USART1)              */
osMutexId_t        can_mutex  = NULL;   /* envoi CAN (plusieurs taches) */
osMutexId_t        i2c2_mutex = NULL;   /* bus I2C2 : VL53L0X + LSM6DSL */
osMessageQueueId_t canQueue   = NULL;   /* ISR CAN -> tache CanRx       */
osThreadId_t       canRxTaskHandle, controlTaskHandle;
osThreadId_t       distTaskHandle, accTaskHandle, inputTaskHandle, displayTaskHandle;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C3_Init(void);
static void MX_I2C2_Init(void);
static void MX_ADC1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int _write(int file, char *ptr, int len)
{
    /* printf protege par un mutex : plusieurs taches affichent sur PuTTY */
    int locked = (uart_mutex != NULL) && (osKernelGetState() == osKernelRunning);
    (void)file;
    if (locked) osMutexAcquire(uart_mutex, osWaitForever);
    HAL_UART_Transmit(&huart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    if (locked) osMutexRelease(uart_mutex);
    return len;
}

static void CAN_Start(void)
{
    CAN_FilterTypeDef f = {0};
    f.FilterBank           = 0;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh         = 0x0000;
    f.FilterIdLow          = 0x0000;
    f.FilterMaskIdHigh     = 0x0000;
    f.FilterMaskIdLow      = 0x0000;
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterActivation     = ENABLE;

    if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) Error_Handler();
    if (HAL_CAN_Start(&hcan1) != HAL_OK) Error_Handler();
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)
        Error_Handler();
}

#if NODE_ROLE != NODE_DISPLAY
/* Envoi d'une trame CAN standard (len = 1 a 8 octets), protege par un mutex */
static void CAN_Send(uint32_t id, uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef tx;
    uint32_t mailbox;
    HAL_StatusTypeDef st;

    tx.StdId              = id;
    tx.ExtId              = 0;
    tx.IDE                = CAN_ID_STD;
    tx.RTR                = CAN_RTR_DATA;
    tx.DLC                = len;
    tx.TransmitGlobalTime = DISABLE;

    if (can_mutex) osMutexAcquire(can_mutex, osWaitForever);
    st = HAL_CAN_AddTxMessage(&hcan1, &tx, data, &mailbox);
    if (can_mutex) osMutexRelease(can_mutex);

    if (st != HAL_OK) printf("Erreur envoi CAN\r\n");
}
#endif

/* Reception CAN (interruption) : on copie juste la trame dans la file d'attente.
   Le decodage est fait par la tache CanRx. Priorite NVIC >= 5 obligatoire (voir main). */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx;
    CanMsg_t m;

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx, m.d) != HAL_OK) break;
        m.id  = (uint16_t)rx.StdId;
        m.dlc = (uint8_t)rx.DLC;
        if (canQueue) osMessageQueuePut(canQueue, &m, 0, 0);   /* depuis une ISR : timeout = 0 */
    }
}

/* ===================================================================== */
/*                        NOEUD MOTEUR : fonctions                       */
/* ===================================================================== */
#if NODE_ROLE == NODE_MOTOR

/* Commande du L298N : duty 0..100 (%), dir 1 = avant, 0 = arriere
   (appelee uniquement par la tache Control, apres init) */
static void Motor_Set(uint8_t duty, uint8_t dir)
{
    static uint8_t prev_duty = 0;

    if (duty > 100) duty = 100;
    if (duty > DUTY_MAX) duty = DUTY_MAX;

    if (duty == 0)
    {
        HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);
    }
    else if (dir)
    {
        HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(IN1_GPIO_Port, IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(IN2_GPIO_Port, IN2_Pin, GPIO_PIN_SET);
    }

    if (prev_duty == 0 && duty > 0)
    {
        __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 100);   /* impulsion de demarrage */
        if (osKernelGetState() == osKernelRunning) osDelay(10); else HAL_Delay(10);
    }
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, duty);
    prev_duty = duty;
}

/* Vitesse de sortie d'arbre en tr/min (signee).
   Utilise le temps reellement ecoule entre deux appels. */
static float Speed_Rpm(void)
{
    static uint32_t last = 0, last_ms = 0;
    uint32_t now = __HAL_TIM_GET_COUNTER(&htim2);     /* TIM2 = compteur 32 bits */
    uint32_t ms  = HAL_GetTick();
    uint32_t dt  = ms - last_ms;
    if (dt == 0) dt = 1;
    int32_t delta = (int32_t)(now - last);
    last = now;
    last_ms = ms;

    float counts_per_s = (float)delta * 1000.0f / (float)dt;
    return counts_per_s * 60.0f / (MOTOR_PPR * 4.0f * GEAR_RATIO);   /* x4 : mode encodeur TI1+TI2 */
}

#if USE_PI
static float pi_i = 0.0f;                  /* terme integral (en % de duty) */

static void PI_Reset(void)
{
    pi_i = 0.0f;
}

/* Regulateur PI : target et meas en tr/min (valeurs positives), dt en secondes.
   Retourne le duty (0..DUTY_MAX). Anti-windup : on n'integre pas quand la sortie sature. */
static uint8_t PI_Step(float target, float meas, float dt)
{
    float err   = target - meas;
    float i_new = pi_i + PI_KI * err * dt;
    float u;

    if (i_new < 0.0f)             i_new = 0.0f;
    if (i_new > (float)DUTY_MAX)  i_new = (float)DUTY_MAX;

    u = PI_KP * err + i_new;
    if (u > (float)DUTY_MAX) { u = (float)DUTY_MAX; if (err > 0.0f) i_new = pi_i; }
    if (u < 0.0f)            { u = 0.0f;            if (err < 0.0f) i_new = pi_i; }

    pi_i = i_new;
    return (uint8_t)(u + 0.5f);
}
#endif /* USE_PI */

#endif /* NODE_MOTOR */

/* ===================================================================== */
/*                      NOEUD AFFICHEUR : fonctions                      */
/* ===================================================================== */
#if NODE_ROLE == NODE_DISPLAY

/* ---- LCD HD44780 via PCF8574 : P0=RS P1=RW P2=E P3=Backlight P4..P7=D4..D7 ---- */
static void lcd_write4(uint8_t nibble, uint8_t rs)
{
    uint8_t data = (uint8_t)((nibble << 4) | 0x08 | (rs ? 0x01 : 0x00));   /* 0x08 = retroeclairage */
    uint8_t buf[2] = { (uint8_t)(data | 0x04), data };                     /* E=1 puis E=0 */
    HAL_I2C_Master_Transmit(&hi2c3, LCD_I2C_ADDR, buf, 2, 10);
}

static void lcd_send(uint8_t byte, uint8_t rs)
{
    lcd_write4(byte >> 4, rs);
    lcd_write4(byte & 0x0F, rs);
}

static void lcd_cmd(uint8_t cmd)
{
    lcd_send(cmd, 0);
    if (cmd <= 0x03) HAL_Delay(2);          /* clear / home : 2 ms */
}

static void lcd_init(void)
{
    HAL_Delay(50);
    lcd_write4(0x03, 0); HAL_Delay(5);
    lcd_write4(0x03, 0); HAL_Delay(1);
    lcd_write4(0x03, 0); HAL_Delay(1);
    lcd_write4(0x02, 0); HAL_Delay(1);      /* passage en mode 4 bits */
    lcd_cmd(0x28);                          /* 4 bits, 2 lignes, 5x8 */
    lcd_cmd(0x0C);                          /* affichage ON, curseur OFF */
    lcd_cmd(0x06);                          /* ecriture vers la droite */
    lcd_cmd(0x01);                          /* efface */
}

/* ecrit exactement 16 caracteres sur la ligne row (0 ou 1) */
static void lcd_print(uint8_t row, const char *s)
{
    lcd_cmd(row ? 0xC0 : 0x80);
    for (int i = 0; i < 16; i++)
    {
        char c = (*s) ? *s++ : ' ';
        lcd_send((uint8_t)c, 1);
    }
}

/* Page 1 - Ligne 1 : sens + distance      ex : "AV Dist: 450mm"
            Ligne 2 : vitesse              ex : "Vit:  120 tr/min" */
static void LCD_Update(int speed_ok)
{
    char l[24], dtxt[8];
    uint16_t dist = dist_mm;
    int sens = cmd_dir;

    if (dist == 0xFFFF) snprintf(dtxt, sizeof dtxt, " ---");
    else                snprintf(dtxt, sizeof dtxt, "%4u", (unsigned)dist);

    if (obstacle && sens) snprintf(l, sizeof l, "STOP Dist:%smm", dtxt);
    else                  snprintf(l, sizeof l, "%s Dist:%smm", sens ? "AV" : "AR", dtxt);
    lcd_print(0, l);

    if (speed_ok) snprintf(l, sizeof l, "Vit:%5d tr/min", (int)rpm_rx);
    else          snprintf(l, sizeof l, "Vit:  --- tr/min");
    lcd_print(1, l);
}

/* Page 2 : accelerations en mg */
static void LCD_UpdateAcc(void)
{
    char l[24];
    int shock = (shock_tick != 0) && (HAL_GetTick() - shock_tick < SHOCK_HOLD_MS);

    if (!acc_valid)
    {
        lcd_print(0, "Accel: ---");
        lcd_print(1, "");
        return;
    }
    if (acc_stop)                                   /* moteur coupe par la securite */
    {
        lcd_print(0, (acc_stop == 2) ? "STOP CHOC" : "STOP INCL");
        snprintf(l, sizeof l, "X%+5d Y%+5d", (int)acc_x, (int)acc_y);
        lcd_print(1, l);
        return;
    }
    snprintf(l, sizeof l, "X%+5d Y%+5d", (int)acc_x, (int)acc_y);
    lcd_print(0, l);
    snprintf(l, sizeof l, "Z%+5d %s", (int)acc_z,
             shock ? "CHOC" : (acc_flags & 1) ? "INCL" : "mg");
    lcd_print(1, l);
}

#endif /* NODE_DISPLAY */

/* ===================================================================== */
/*                      NOEUD CAPTEURS : fonctions                       */
/* ===================================================================== */
#if NODE_ROLE == NODE_SENSORS

/* Reinitialise le peripherique I2C2 si le bus plante (parasites, fil mal branche...) */
static uint32_t i2c_recover_count = 0;
static void I2C2_Recover(void)
{
    HAL_I2C_DeInit(&hi2c2);
    HAL_I2C_Init(&hi2c2);
    HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE);
    HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0);
    i2c_recover_count++;
    printf("I2C2 reinitialise (%lu)\r\n", (unsigned long)i2c_recover_count);
}

/* ================= VL53L0X : lecture directe des registres ================= */
#define VL53_ADDR   0x52            /* adresse 8 bits pour HAL */
static uint8_t vl53_stop_var = 0;

static void vl_wr(uint8_t reg, uint8_t val)
{
    HAL_I2C_Mem_Write(&hi2c2, VL53_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TO_MS);
}

static uint8_t vl_rd(uint8_t reg)
{
    uint8_t v = 0;
    HAL_I2C_Mem_Read(&hi2c2, VL53_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &v, 1, I2C_TO_MS);
    return v;
}

/* calibration de reference : vhv_byte = 0x40 (VHV) ou 0x00 (phase) */
static int vl_calib(uint8_t vhv_byte)
{
    uint32_t t0 = HAL_GetTick();
    vl_wr(0x00, 0x01 | vhv_byte);
    while ((vl_rd(0x13) & 0x07) == 0)
        if (HAL_GetTick() - t0 > 200) return -1;
    vl_wr(0x0B, 0x01);
    vl_wr(0x00, 0x00);
    return 0;
}

/* retourne 0 si OK, -1 capteur absent, -2 calibration VHV, -3 calibration phase */
int VL53_Init(void)
{
    if (vl_rd(0xC0) != 0xEE) return -1;

    vl_wr(0x89, vl_rd(0x89) | 0x01);         /* I/O en 2,8 V */
    vl_wr(0x88, 0x00);                       /* I2C mode standard */

    /* stop variable */
    vl_wr(0x80, 0x01); vl_wr(0xFF, 0x01); vl_wr(0x00, 0x00);
    vl53_stop_var = vl_rd(0x91);
    vl_wr(0x00, 0x01); vl_wr(0xFF, 0x00); vl_wr(0x80, 0x00);

    /* desactiver deux controles de limite de signal, limite finale a 0,25 MCPS */
    vl_wr(0x60, vl_rd(0x60) | 0x12);
    vl_wr(0x44, 0x00); vl_wr(0x45, 0x20);

    vl_wr(0x01, 0xFF);                       /* sequence complete */

    /* interruption "nouvel echantillon pret" */
    vl_wr(0x0A, 0x04);
    vl_wr(0x84, vl_rd(0x84) & ~0x10);
    vl_wr(0x0B, 0x01);

    vl_wr(0x01, 0xE8);                       /* sequence par defaut */

    vl_wr(0x01, 0x01);
    if (vl_calib(0x40) != 0) return -2;      /* calibration VHV */
    vl_wr(0x01, 0x02);
    if (vl_calib(0x00) != 0) return -3;      /* calibration phase */

    vl_wr(0x01, 0xE8);                       /* remettre la sequence normale */
    return 0;
}

/* mesure unique : distance en mm, ou 0xFFFF si erreur / hors portee */
uint16_t VL53_Read(void)
{
    uint8_t  b[2];
    uint32_t t0;

    vl_err = 0;

    vl_wr(0x80, 0x01); vl_wr(0xFF, 0x01); vl_wr(0x00, 0x00);
    vl_wr(0x91, vl53_stop_var);
    vl_wr(0x00, 0x01); vl_wr(0xFF, 0x00); vl_wr(0x80, 0x00);

    vl_wr(0x00, 0x01);                       /* lancer la mesure */

    t0 = HAL_GetTick();
    while (vl_rd(0x00) & 0x01)               /* attendre le demarrage */
        if (HAL_GetTick() - t0 > 100) { vl_err = 1; return 0xFFFF; }

    t0 = HAL_GetTick();
    while ((vl_rd(0x13) & 0x07) == 0)        /* attendre la fin de mesure */
        if (HAL_GetTick() - t0 > 100) { vl_err = 2; return 0xFFFF; }

    if (HAL_I2C_Mem_Read(&hi2c2, VL53_ADDR, 0x1E, I2C_MEMADD_SIZE_8BIT, b, 2, I2C_TO_MS) != HAL_OK)
    { vl_err = 3; return 0xFFFF; }
    vl_wr(0x0B, 0x01);                       /* effacer l'interruption */

    vl_raw = ((uint16_t)b[0] << 8) | b[1];
    return (vl_raw >= 8190) ? 0xFFFF : vl_raw;
}

/* ================= LSM6DSL : accelerometre (I2C2) ================= */
/* retourne 0 si OK, -1 pas de reponse I2C, -2 mauvais WHO_AM_I */
static int LSM_Init(void)
{
    uint8_t v;
    if (HAL_I2C_Mem_Read(&hi2c2, LSM_ADDR, 0x0F, I2C_MEMADD_SIZE_8BIT, &v, 1, I2C_TO_MS) != HAL_OK) return -1;
    if (v != 0x6A) return -2;

    v = 0x44;   /* CTRL3_C : BDU + auto-increment */
    HAL_I2C_Mem_Write(&hi2c2, LSM_ADDR, 0x12, I2C_MEMADD_SIZE_8BIT, &v, 1, I2C_TO_MS);
    v = 0x40;   /* CTRL1_XL : 104 Hz, +/-2 g */
    HAL_I2C_Mem_Write(&hi2c2, LSM_ADDR, 0x10, I2C_MEMADD_SIZE_8BIT, &v, 1, I2C_TO_MS);
    return 0;
}

/* lecture X,Y,Z en mg (0.061 mg/LSB en +/-2 g) ; 0 si OK */
static int LSM_ReadAcc(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t b[6];
    if (HAL_I2C_Mem_Read(&hi2c2, LSM_ADDR, 0x28, I2C_MEMADD_SIZE_8BIT, b, 6, I2C_TO_MS) != HAL_OK)
        return -1;
    int16_t rx = (int16_t)(b[0] | (b[1] << 8));
    int16_t ry = (int16_t)(b[2] | (b[3] << 8));
    int16_t rz = (int16_t)(b[4] | (b[5] << 8));
    *x = (int16_t)((int32_t)rx * 61 / 1000);
    *y = (int16_t)((int32_t)ry * 61 / 1000);
    *z = (int16_t)((int32_t)rz * 61 / 1000);
    return 0;
}

/* ================= Potentiometre (PC3 = ADC1_IN4) ================= */
/* moyenne de 8 mesures (0..4095) */
static uint16_t Pot_Lire(void)
{
    uint32_t s = 0;
    for (int i = 0; i < 8; i++)
    {
        HAL_ADC_Start(&hadc1);
        HAL_ADC_PollForConversion(&hadc1, 10);
        s += HAL_ADC_GetValue(&hadc1);
    }
    HAL_ADC_Stop(&hadc1);
    return (uint16_t)(s / 8);
}

/* Transforme 0..4095 en vitesse 0 ou DUTY_MIN..DUTY_MAX */
static uint8_t Pot_VersDuty(uint16_t raw)
{
    static uint8_t actif = 0;
    if (!actif && raw > POT_START)      actif = 1;
    else if (actif && raw < POT_STOP)   actif = 0;
    if (!actif) return 0;

    uint32_t d = DUTY_MIN + (uint32_t)(raw - POT_STOP) * (DUTY_MAX - DUTY_MIN) / (4095 - POT_STOP);
    if (d > DUTY_MAX) d = DUTY_MAX;
    return (uint8_t)d;
}

#endif /* NODE_SENSORS */

/* ===================================================================== */
/*                           TACHES FreeRTOS                             */
/* ===================================================================== */

/* ---- Tache CanRx (les 3 cartes) : decode les trames recues ---- */
static void TaskCanRx(void *arg)
{
    CanMsg_t m;
    (void)arg;

    for (;;)
    {
        if (osMessageQueueGet(canQueue, &m, NULL, osWaitForever) != osOK) continue;
        const uint8_t *d = m.d;

        if (m.id == ID_CMD && m.dlc >= 2)         /* consigne (moteur, afficheur) */
        {
#if NODE_ROLE == NODE_DISPLAY
            if (cmd_dir != d[1]) osThreadFlagsSet(displayTaskHandle, FLAG_REFRESH);   /* LCD a jour tout de suite */
#endif
            cmd_duty = d[0];
            cmd_dir  = d[1];
            cmd_tick = HAL_GetTick();
            cmd_seen = 1;
        }
        else if (m.id == ID_SPEED && m.dlc >= 2)  /* vitesse mesuree (capteurs, afficheur) */
        {
            rpm_rx      = (int16_t)(d[0] | (d[1] << 8));
            rpm_rx_tick = HAL_GetTick();
#if NODE_ROLE == NODE_DISPLAY
            {
                int16_t a = (rpm_rx < 0) ? -rpm_rx : rpm_rx;
                HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, (a >= RPM_ALERTE) ? GPIO_PIN_SET : GPIO_PIN_RESET);
            }
#endif
        }
        else if (m.id == ID_DIST && m.dlc >= 2)   /* distance + obstacle (moteur, afficheur) */
        {
            dist_mm = (uint16_t)(d[0] | (d[1] << 8));
            if (m.dlc >= 3) obstacle = d[2];
            dist_rx_tick = HAL_GetTick();
        }
        else if (m.id == ID_ACC && m.dlc >= 7)    /* accelerometre + securite (moteur, afficheur) */
        {
            acc_x     = (int16_t)(d[0] | (d[1] << 8));
            acc_y     = (int16_t)(d[2] | (d[3] << 8));
            acc_z     = (int16_t)(d[4] | (d[5] << 8));
            acc_flags = d[6];
            acc_stop  = (m.dlc >= 8) ? d[7] : 0;
            if (d[6] & 0x02) shock_tick = HAL_GetTick();
            acc_rx_tick = HAL_GetTick();
            acc_valid   = 1;
        }
    }
}

/* ===================================================================== */
#if NODE_ROLE == NODE_MOTOR
/* ===================================================================== */

/* ---- Tache Control (moteur) : SEULE tache qui commande le moteur ----
   Toutes les PI_PERIOD_MS : mesure la vitesse, applique la consigne en tenant compte du
   timeout CAN, de l'obstacle et de la securite (choc / inclinaison), puis regule en PI.
   Toutes les 200 ms : envoie la vitesse mesuree sur le bus (ID_SPEED). */
static void TaskControl(void *arg)
{
    uint32_t t = osKernelGetTickCount();
    uint8_t  n = 0;
    (void)arg;

#if PI_LOG
    printf("t_ms;consigne_rpm;vitesse_rpm;duty;sens\r\n");
#endif

    for (;;)
    {
        t += PI_PERIOD_MS;
        osDelayUntil(t);

        float   rpm  = Speed_Rpm();                          /* signee selon le sens de rotation */
        float   meas = (rpm < 0.0f) ? -rpm : rpm;
        uint8_t duty = cmd_duty;
        uint8_t dir  = cmd_dir;
        uint8_t out  = 0;
        float   target = 0.0f;

        if (HAL_GetTick() - cmd_tick > CMD_TIMEOUT_MS) { duty = 0; dir = 1; }   /* plus de consigne : arret */
#if OBSTACLE_STOP
        if (dir && obstacle) duty = 0;                       /* obstacle devant : pas d'avance */
#endif
#if ACC_STOP
        if (acc_stop) duty = 0;                              /* choc / inclinaison : bloque dans les 2 sens */
#endif

#if USE_PI
        target = (float)duty * RPM_MAX / (float)DUTY_MAX;    /* consigne en tr/min */
        if (duty == 0) { PI_Reset(); out = 0; }
        else           { out = PI_Step(target, meas, (float)PI_PERIOD_MS / 1000.0f); }
#else
        out = duty;                                          /* boucle ouverte */
        (void)meas;
#endif
        Motor_Set(out, dir);

        if (++n >= SPEED_TX_DIV)
        {
            int16_t r = (int16_t)rpm;
            uint8_t d[2] = { (uint8_t)(r & 0xFF), (uint8_t)((r >> 8) & 0xFF) };
            n = 0;
            CAN_Send(ID_SPEED, d, 2);
#if PI_LOG
            printf("%lu;%d;%d;%d;%s\r\n", (unsigned long)HAL_GetTick(),
                   (int)target, (int)rpm, (int)out, dir ? "AV" : "AR");
#endif
        }
    }
}

/* ===================================================================== */
#elif NODE_ROLE == NODE_SENSORS
/* ===================================================================== */

/* ---- Tache Input (capteurs) : potentiometre, bouton, envoi de la consigne ---- */
static void TaskInput(void *arg)
{
    uint32_t t_pot = 0, t_send = 0, t_pause = 0, t_log = 0;
    uint8_t  duty_pot = 0, pause_on = 0, prev_btn = 1, idle_lvl = 0xFF;
    (void)arg;

    for (;;)
    {
        /* 1) potentiometre : lecture toutes les 50 ms */
        if (HAL_GetTick() - t_pot >= 50)
        {
            t_pot = HAL_GetTick();
            g_pot_raw = Pot_Lire();
            duty_pot  = Pot_VersDuty(g_pot_raw);
        }

        /* 2) bouton bleu : change le sens a tout moment */
        uint8_t btn = (uint8_t)HAL_GPIO_ReadPin(bouton_bleu_GPIO_Port, bouton_bleu_Pin);
        if (idle_lvl == 0xFF) { idle_lvl = btn; prev_btn = btn; }

        if (prev_btn == idle_lvl && btn != idle_lvl)
        {
            g_sens   = !g_sens;
            pause_on = 1;                    /* petit arret avant de repartir dans l'autre sens */
            t_pause  = HAL_GetTick();
            printf("Sens : %s\r\n", g_sens ? "AVANT" : "ARRIERE");
            osDelay(50);                     /* anti-rebond */
        }
        prev_btn = btn;

        /* 3) consigne envoyee = potentiometre, sauf pendant la pause */
        if (pause_on && (HAL_GetTick() - t_pause >= PAUSE_SENS_MS)) pause_on = 0;
        g_duty = pause_on ? 0 : duty_pot;

        /* 4) envoi de la consigne toutes les 200 ms */
        if (HAL_GetTick() - t_send >= 200)
        {
            uint8_t d[2] = { g_duty, g_sens };
            t_send = HAL_GetTick();
            CAN_Send(ID_CMD, d, 2);
        }

        /* 5) trace PuTTY toutes les 500 ms */
        if (HAL_GetTick() - t_log >= 500)
        {
            t_log = HAL_GetTick();
            printf("Pot=%u  Consigne=%d%% %s  Vitesse=%d tr/min\r\n",
                   (unsigned)g_pot_raw, (int)g_duty, g_sens ? "AV" : "AR", (int)rpm_rx);
        }

        osDelay(10);
    }
}

/* ---- Tache Dist : VL53L0X, detection d'obstacle, envoi CAN 0x300 ---- */
static void TaskDist(void *arg)
{
    uint32_t t = osKernelGetTickCount();
    uint8_t  near_cnt = 0, none_cnt = 0;
    (void)arg;

    for (;;)
    {
        t += DIST_PERIOD_MS;
        osDelayUntil(t);

        osMutexAcquire(i2c2_mutex, osWaitForever);
        uint16_t mm = VL53_Read();
        if (vl_err) I2C2_Recover();                 /* timeout / erreur I2C : on relance le bus */
        osMutexRelease(i2c2_mutex);
        dist_mm = mm;

#if OBSTACLE_STOP
        if (mm != 0xFFFF && mm < OBSTACLE_MM)
        {
            none_cnt = 0;
            if (near_cnt < 255) near_cnt++;
            if (near_cnt >= OBSTACLE_CONFIRM) obstacle = 1;
        }
        else if (mm != 0xFFFF)                      /* mesure valide, plus loin que le seuil */
        {
            near_cnt = 0; none_cnt = 0;
            if (mm > OBSTACLE_CLEAR_MM) obstacle = 0;       /* voie libre (avec marge) */
        }
        else                                        /* pas de mesure */
        {
            near_cnt = 0;
            if (none_cnt < 255) none_cnt++;
            if (none_cnt >= OBSTACLE_FREE_N) obstacle = 0;
        }
#endif

        {
            uint8_t dd[3] = { (uint8_t)(mm & 0xFF), (uint8_t)(mm >> 8), obstacle };
            CAN_Send(ID_DIST, dd, 3);
        }

        if (mm == 0xFFFF) printf("Dist: hors portee (raw=%u err=%u)\r\n", vl_raw, vl_err);
        else              printf("Dist: %u mm%s\r\n", (unsigned)mm, obstacle ? "  -> OBSTACLE" : "");
    }
}

/* ---- Tache Acc : LSM6DSL, detection inclinaison / choc, securite, envoi CAN 0x400 ---- */
static void TaskAcc(void *arg)
{
    uint32_t t = osKernelGetTickCount();
    uint8_t  tilt_cnt = 0, tilt_on = 0, prev_safety = 0, na = 0;
    (void)arg;

    for (;;)
    {
        t += ACC_PERIOD_MS;
        osDelayUntil(t);
        if (!lsm_ok) continue;

        int16_t ax, ay, az;
        osMutexAcquire(i2c2_mutex, osWaitForever);
        int rc = LSM_ReadAcc(&ax, &ay, &az);
        if (rc != 0) I2C2_Recover();
        osMutexRelease(i2c2_mutex);
        if (rc != 0) continue;

        int32_t sq = (int32_t)ax * ax + (int32_t)ay * ay + (int32_t)az * az;
        uint8_t fl = 0;
        if (abs(ax) > ACC_TILT_MG || abs(ay) > ACC_TILT_MG) fl |= 0x01;  /* incline */
        if (sq > ACC_SHOCK_MG2)                              fl |= 0x02;  /* choc */

#if ACC_STOP
        {
            uint8_t st = 0;

            if (abs(ax) > ACC_TILT_MG || abs(ay) > ACC_TILT_MG)
            {
                if (tilt_cnt < 255) tilt_cnt++;
                if (tilt_cnt >= ACC_CONFIRM) tilt_on = 1;
            }
            else if (abs(ax) < ACC_TILT_CLEAR_MG && abs(ay) < ACC_TILT_CLEAR_MG)
            {
                tilt_cnt = 0; tilt_on = 0;                   /* a plat : fin d'inclinaison */
            }

            if (fl & 0x02)    st = 2;                        /* choc */
            else if (tilt_on) st = 1;                        /* inclinaison */

            /* verrouillage : on ne repart que si la cause a disparu ET consigne a zero */
            if (st > safety) safety = st;
            else if (st == 0 && g_duty == 0) safety = 0;

            if (safety != prev_safety)
            {
                prev_safety = safety;
                if (safety) printf("SECURITE : STOP %s\r\n", (safety == 2) ? "CHOC" : "INCLINAISON");
                else        printf("SECURITE : moteur libere\r\n");
            }
        }
#else
        (void)tilt_cnt; (void)tilt_on; (void)prev_safety;
#endif

        {
            uint8_t da[8] = { (uint8_t)(ax & 0xFF), (uint8_t)((ax >> 8) & 0xFF),
                              (uint8_t)(ay & 0xFF), (uint8_t)((ay >> 8) & 0xFF),
                              (uint8_t)(az & 0xFF), (uint8_t)((az >> 8) & 0xFF), fl, safety };
            CAN_Send(ID_ACC, da, 8);
        }

        if (++na >= 5)
        {
            na = 0;
            printf("Acc X=%d Y=%d Z=%d mg%s%s\r\n", ax, ay, az,
                   (fl & 1) ? "  INCLINE" : "", (fl & 2) ? "  CHOC" : "");
        }
    }
}

/* ===================================================================== */
#else /* NODE_DISPLAY */
/* ===================================================================== */

/* ---- Tache Display (afficheur) : LCD (2 pages) + PuTTY toutes les 500 ms ---- */
static void TaskDisplay(void *arg)
{
    (void)arg;

    for (;;)
    {
        osThreadFlagsWait(FLAG_REFRESH, osFlagsWaitAny, 500);   /* reveil par changement de sens, sinon toutes les 500 ms */

        uint32_t now = HAL_GetTick();
        int link_ok  = cmd_seen && (now - cmd_tick < LINK_TIMEOUT_MS);
        int speed_ok = (rpm_rx_tick != 0) && (now - rpm_rx_tick < SPEED_TIMEOUT_MS);

        if (now - dist_rx_tick > DIST_TIMEOUT_MS) { dist_mm = 0xFFFF; obstacle = 0; }
        if (now - acc_rx_tick  > ACC_TIMEOUT_MS)  { acc_valid = 0; acc_stop = 0; }
        if (!speed_ok) HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);

        if (!link_ok)                                           /* pas de consigne : calculateur capteurs absent */
        {
            lcd_print(0, cmd_seen ? "Liaison perdue" : "Attente CAN...");
            lcd_print(1, "Calc. capteurs");
            printf("Pas de consigne CAN (calculateur capteurs)\r\n");
            continue;
        }

        int shock_recent = (shock_tick != 0) && (now - shock_tick < SHOCK_HOLD_MS);
        if (shock_recent || acc_stop || ((now / LCD_PAGE_MS) % 2))
            LCD_UpdateAcc();
        else
            LCD_Update(speed_ok);

        if (dist_mm == 0xFFFF)
            printf("Consigne=%d%% %s  Vitesse=%d tr/min  Dist=---\r\n",
                   (int)cmd_duty, cmd_dir ? "AV" : "AR", (int)rpm_rx);
        else
            printf("Consigne=%d%% %s  Vitesse=%d tr/min  Dist=%u mm\r\n",
                   (int)cmd_duty, cmd_dir ? "AV" : "AR", (int)rpm_rx, (unsigned)dist_mm);

        if (acc_valid)
            printf("Acc X=%d Y=%d Z=%d mg flags=%u stop=%u\r\n",
                   (int)acc_x, (int)acc_y, (int)acc_z, (unsigned)acc_flags, (unsigned)acc_stop);
    }
}

#endif /* NODE_ROLE */

/* cree une tache et s'arrete avec un message si la memoire (heap FreeRTOS) est insuffisante */
static osThreadId_t StartTask(const char *name, osThreadFunc_t fn, osPriority_t prio, uint32_t stack_bytes)
{
    osThreadAttr_t a = {0};
    a.name       = name;
    a.priority   = prio;
    a.stack_size = stack_bytes;
    osThreadId_t h = osThreadNew(fn, NULL, &a);
    if (h == NULL)
    {
        printf("Erreur creation tache %s (heap FreeRTOS trop petit ?)\r\n", name);
        Error_Handler();
    }
    return h;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CAN1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_I2C3_Init();
  MX_I2C2_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  setvbuf(stdout, NULL, _IONBF, 0);

  /* --- noyau FreeRTOS + objets de synchronisation --- */
  osKernelInitialize();
  {
      const osMutexAttr_t mx = { .attr_bits = osMutexPrioInherit };
      uart_mutex = osMutexNew(&mx);
      can_mutex  = osMutexNew(&mx);
      i2c2_mutex = osMutexNew(&mx);
  }
  canQueue = osMessageQueueNew(CAN_QUEUE_LEN, sizeof(CanMsg_t), NULL);
  if (!uart_mutex || !can_mutex || !i2c2_mutex || !canQueue) Error_Handler();

  /* --- initialisation des peripheriques (avant le scheduler : HAL_Delay OK car le tick HAL est sur TIM6) --- */
#if NODE_ROLE == NODE_MOTOR
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  Motor_Set(0, 1);
  cmd_tick = HAL_GetTick();
#endif

#if NODE_ROLE == NODE_DISPLAY
  lcd_init();
  lcd_print(0, "Afficheur CAN");
  lcd_print(1, "Attente CAN...");
#endif

#if NODE_ROLE == NODE_SENSORS
  /* --- potentiometre : calibration de l'ADC --- */
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) Error_Handler();

  /* --- VL53L0X (I2C2) --- */
  HAL_GPIO_WritePin(VL53L0X_XSHUT_GPIO_Port, VL53L0X_XSHUT_Pin, GPIO_PIN_RESET);
  HAL_Delay(10);
  HAL_GPIO_WritePin(VL53L0X_XSHUT_GPIO_Port, VL53L0X_XSHUT_Pin, GPIO_PIN_SET);
  HAL_Delay(10);

  if (HAL_I2C_IsDeviceReady(&hi2c2, 0x52, 3, 100) == HAL_OK)
      printf("VL53L0X detecte (0x52)\r\n");
  else
      printf("VL53L0X ABSENT\r\n");

  {
      int r = VL53_Init();
      if (r == 0) printf("VL53L0X init OK\r\n");
      else        printf("VL53L0X init ERREUR (%d)\r\n", r);
  }

  /* --- LSM6DSL (I2C2) --- */
  {
      int r = LSM_Init();
      if (r == 0) { lsm_ok = 1; printf("LSM6DSL init OK\r\n"); }
      else        printf("LSM6DSL init ERREUR (%d)\r\n", r);
  }
#endif

  /* --- creation des taches (priorite haute = urgent) --- */
#if NODE_ROLE == NODE_MOTOR
  controlTaskHandle = StartTask("Control", TaskControl, osPriorityAboveNormal, STACK_PRINTF);
  canRxTaskHandle   = StartTask("CanRx",   TaskCanRx,   osPriorityHigh,        STACK_LIGHT);
#elif NODE_ROLE == NODE_SENSORS
  canRxTaskHandle   = StartTask("CanRx",   TaskCanRx,   osPriorityHigh,        STACK_LIGHT);
  inputTaskHandle   = StartTask("Input",   TaskInput,   osPriorityNormal,      STACK_PRINTF);
  accTaskHandle     = StartTask("Acc",     TaskAcc,     osPriorityNormal,      STACK_PRINTF);
  distTaskHandle    = StartTask("Dist",    TaskDist,    osPriorityBelowNormal, STACK_PRINTF);
#else
  canRxTaskHandle   = StartTask("CanRx",   TaskCanRx,   osPriorityHigh,        STACK_LIGHT);
  displayTaskHandle = StartTask("Display", TaskDisplay, osPriorityBelowNormal, STACK_PRINTF);
#endif

  /* --- CAN : l'interruption appelle des fonctions FreeRTOS, sa priorite NVIC doit etre >= 5 --- */
  HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 5, 0);
  CAN_Start();
  printf("CAN pret (%s) - FreeRTOS\r\n", ROLE_NAME);

  osKernelStart();            /* ne retourne jamais */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_247CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief CAN1 Initialization Function
  * @retval None
  */
static void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 10;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_4TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_11TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x10D19CE4;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.Timing = 0x10D19CE4;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 79;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 99;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief USART1 Initialization Function
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOC, IN2_Pin|IN1_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(VL53L0X_XSHUT_GPIO_Port, VL53L0X_XSHUT_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin : bouton_bleu_Pin */
  GPIO_InitStruct.Pin = bouton_bleu_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(bouton_bleu_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : IN2_Pin IN1_Pin VL53L0X_XSHUT_Pin */
  GPIO_InitStruct.Pin = IN2_Pin|IN1_Pin|VL53L0X_XSHUT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : LED2_Pin */
  GPIO_InitStruct.Pin = LED2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   Le tick HAL est fourni par TIM6 (SysTick est utilise par FreeRTOS).
  *         CubeMX genere deja cette fonction quand TIM6 est choisi comme Timebase :
  *         ne la garder qu'une seule fois.
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */

  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

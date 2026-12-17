/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define NB_AXES 5u   /* ordre partout : 0 pouce, 1 index, 2 majeur, 3 annulaire, 4 auriculaire */

/* Etats globaux de la main (octet " etat " de la telemetrie) */
typedef enum {
  ETAT_INIT          = 0, /* EN haut, PWM 0 : reveil des pilotes, mesure des decalages CS */
  ETAT_ATTENTE_REF   = 1, /* pret, position inconnue : aucun mouvement accepte          */
  ETAT_REFERENCEMENT = 2, /* fermeture lente jusqu'a la hausse du courant -> zero      */
  ETAT_SUIVI         = 3, /* PID de position vers la consigne recue                    */
  ETAT_ARRET         = 4  /* EN bas, PWM 0, verrouille jusqu'au rearmement explicite   */
} EtatMain;

typedef enum { REF_AUCUN = 0, REF_EN_COURS, REF_FAIT } EtatRef;

/* Cablage d'un axe (fixe, tire du .ioc / main.h) */
typedef struct {
  TIM_HandleTypeDef *htim_pwm;
  uint32_t           canal_pwm;
  GPIO_TypeDef      *port_dir;
  uint16_t           pin_dir;
  TIM_HandleTypeDef *htim_enc;   /* NULL : auriculaire, decode en logiciel (EXTI) */
  bool               enc_32bits; /* TIM2/TIM5 : 32 bits, TIM3/TIM4 : 16 bits */
} AxeMateriel;

typedef struct {
  float kp, ki, kd;
  float i_max;
  float integrale;
} Pid;

/* Etat vivant d'un axe : ecrit uniquement par la boucle 1 kHz (TIM9) */
typedef struct {
  int8_t   signe_enc;       /* +1/-1 : ouverture du doigt = position croissante (test T-01) */
  int8_t   signe_moteur;    /* +1/-1 : u > 0 ouvre le doigt (test T-10)                    */
  int32_t  n_ouvert;        /* impulsions entre ferme (0) et ouvert (100 %), mesure par axe */
  uint32_t cnt_prec;        /* dernier CNT lu du timer encodeur                            */
  int32_t  position;        /* impulsions, 0 = ferme (sens reel seulement apres referencement) */
  float    vitesse;         /* impulsions/s, filtree                                       */
  float    cs_mv;           /* tension CS moyenne sur la periode (mV)                      */
  float    offset_mv;       /* tension CS au repos (pilote en frein), mesuree en INIT      */
  float    courant_ma;      /* courant estime (corrige du rapport cyclique), filtre        */
  int32_t  cible;           /* consigne en impulsions                                      */
  float    u;               /* commande appliquee [-1, 1], + = ouverture                   */
  Pid      pid;
  uint16_t ms_calage;       /* duree au-dessus du seuil de calage                          */
  EtatRef  ref;
  uint16_t ms_ref;          /* duree du referencement en cours                             */
  uint16_t ms_ref_courant;  /* duree au-dessus du seuil de fin de course                   */
  uint16_t ms_immobile;     /* duree sans mouvement pendant le referencement               */
  int32_t  pos_immobile;
  float    vitesse_max_ref; /* |vitesse| la plus haute du referencement en cours (imp/s)   */
  int32_t  pos_depart_ref;  /* position au debut du referencement (limite de course)        */
  uint8_t  drapeaux;        /* bits AXE_*                                                  */
} Axe;

/* Copie coherente deposee par la boucle 1 kHz pour la telemetrie */
typedef struct {
  int32_t  position;
  int32_t  cible;
  int32_t  n_ouvert;
  uint16_t cs_mv;
  int16_t  courant_ma;
  int16_t  pwm_pm;          /* commande en pour-mille, signee, + = ouverture */
  uint8_t  drapeaux;
} InstantaneAxe;

typedef struct {
  uint8_t       etat;
  uint8_t       fautes;
  InstantaneAxe axe[NB_AXES];
} Instantane;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ===========================================================================
 *  Protocole UART ESP32 <-> STM32 (USART2, 115200 8N1, PA2 TX -> GPIO16, PA3 RX <- GPIO17)
 *  Toutes les trames : 0xAA, type, donnees, CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF)
 *  calcule sur tous les octets precedents, octet bas d'abord. Entiers petit-boutistes.
 *
 *  ESP32 -> STM32
 *   0x02 consigne absolue (10 octets) : AA 02 c0 c1 c2 c3 c4 seq crcL crcH
 *        cN = ouverture 0..100 % (0 = ferme). Toute valeur > 100 rejette la trame.
 *   0x03 commande systeme (6 octets)  : AA 03 code seq crcL crcH
 *        code 0x01 ARRET, 0x02 REARMEMENT, 0x03 REFERENCEMENT, 0x04 BATTEMENT (heartbeat),
 *             0x05 REINITIALISATION (reset logiciel : positions, references et fautes oubliees)
 *
 *  STM32 -> ESP32
 *   0x10 telemetrie (94 octets, toutes les 20 ms) :
 *     [0] AA [1] 10 [2] seq_tx [3] etat [4] fautes [5] seq de la derniere consigne 0x02 acceptee
 *     [6..9] temps ms (u32) [10..11] duree max boucle 1 kHz en us (u16)
 *     [12 + 16*i] pour chaque moteur i = 0..4 :
 *        +0 id (u8)            +1 position impulsions (i32)  +5 position  pour-mille d'ouverture (i16, 0..1000)
 *        +7 consigne  pour-mille (i16)   +9 tension CS mV (u16)        +11 courant estime mA (i16)
 *        +13 PWM  pour-mille signe (i16, + = ouverture)                +15 drapeaux axe (u8)
 *     [92..93] CRC16
 * =========================================================================== */

/* ---- Boucle et PWM ---- */
#define DT_BOUCLE             0.001f    /* TIM9 : 1 kHz */
#define PWM_PLEIN             4800.0f   /* ARR 4799 + 1 -> 20 kHz */
#define PWM_MAX               0.50f     /* rapport cyclique maximal autorise (0,90 : 100 a 250 imp de
                                         * depassement simules sur la course de 100 deg) */
#define RAMPE_PAR_MS          0.005f    /* hausse max de |u| par ms (0 -> 100 % en 200 ms) */

/* ---- PID de position (erreur en impulsions, sortie en rapport cyclique) : a regler ---- */
#define PID_KP                0.006f    /* 100 impulsions d'erreur -> 60 % */
#define PID_KI                0.010f
#define PID_KD                0.0002f   /* sur la vitesse mesuree (pas de coup de consigne) */
#define PID_I_MAX             0.30f
#define BANDE_MORTE_IMP       3         /* +/-0,24 deg : frein, pas de chasse autour de la cible */
#define FILTRE_VITESSE        0.10f

/* ---- Mesure de courant CS (Pololu G2 : ~ 40 mV/A + decalage) ---- */
#define ADC_NB_CANAUX         5u        /* rangs 1..5 = IN4..IN8 = pouce..auriculaire */
#define ADC_NB_SCANS          8u
#define ADC_TAILLE            (ADC_NB_CANAUX * ADC_NB_SCANS)
#define MV_PAR_PAS            (3300.0f / 4095.0f)
#define MA_PAR_MV             25.0f     /* 1 / 0,040 V/A */
#define COURANT_BLOQUE_MA     5500.0f   /* moteur 37D bloque sous 12 V a 100 % : maximum physique */
#define CS_RAPPORT_MIN        0.15f     /* CS ne lit qu'en conduite : correction bornee a faible PWM */
#define FILTRE_COURANT        0.05f     /* passe-bas ~ 20 ms */
#define OFFSET_DEFAUT_MV      50.0f     /* decalage CS en conduite (fiche Pololu G2) */
#define OFFSET_CS_MAX_MV      200.0f    /* au-dela : mesure de courant douteuse -> ARRET */
#define COURANT_LIMITE_MA     1200.0f   /* au-dela : la commande est reduite proportionnellement */
#define COURANT_CALAGE_MA     1600.0f   /* au-dela pendant DUREE_CALAGE_MS, doigt bloque : ARRET */
#define CALAGE_VITESSE_MAX    200.0f    /* imp/s : plus vite, le doigt bouge, ce n'est pas un calage */
#define DUREE_CALAGE_MS       300u

/* ---- Cinematique (cahier section 5.4) ---- */
#define N_OUVERT_NOMINAL      1244      /* 100 deg de palonnier : 50 deg de chaque cote du repos */
#define MARGE_BUTEE_IMP       40        /* butees logicielles : [-40, n_ouvert + 40] */
#define MARGE_FUITE_IMP       150       /* au-dela : position impossible (emballement) -> reference perdue */

/* ---- Referencement par le courant ---- */
#define REF_AUTO_DEMARRAGE    0         /* 1 : referencement lance seul apres INIT */
#define REF_PWM               0.25f     /* rapport cyclique de fermeture lente */
#define REF_MASQUAGE_MS       300u      /* ignore le courant de demarrage */
#define REF_COURANT_MA        800.0f    /* fin de course : courant au-dessus de ce seuil... */
#define REF_DUREE_COURANT_MS  30u       /* ...pendant cette duree, et seulement si le doigt a ralenti : */
#define REF_RALENTI           0.30f     /* |vitesse| < 30 % de la plus haute vitesse du referencement */
#define REF_VITESSE_MIN       200.0f    /* imp/s : en dessous, le doigt n'a jamais vraiment demarre
                                         * (deja en butee) -> le courant suffit */
#define REF_IMMOBILE_MS       300u      /* ou moteur immobile pendant cette duree */
#define REF_IMMOBILE_IMP      2
#define REF_TIMEOUT_MS        10000u
#define REF_COURSE_MAX_IMP    (N_OUVERT_NOMINAL + 250)  /* ouvert -> ferme + 20 deg ; au-dela, palonnier
                                         * ou biellette detache -> ARRET */

/* ---- Initialisation ---- */
#define INIT_REVEIL_MS        50u       /* EN haut, attente du reveil des pilotes */
#define INIT_OFFSET_MS        200u      /* moyenne des decalages CS, moteurs arretes */
#define SF_CONFIRMATION_MS    20u       /* score SF (+1 par ms bas, -1 par ms haut) -> faute ; > 3 ms (retry surintensite du pilote) */

/* ---- Communication ---- */
#define RX_TAILLE             256u
#define TRAME_SYNCHRO         0xAAu
#define TYPE_CONSIGNE         0x02u
#define TYPE_SYSTEME          0x03u
#define TYPE_TELEMETRIE       0x10u
#define LG_CONSIGNE           10u
#define LG_SYSTEME            6u
#define LG_TRAME_MAX          10u
#define LG_ENTETE_TELEM       12u
#define LG_TELEM_AXE          16u
#define LG_TELEMETRIE         (LG_ENTETE_TELEM + NB_AXES * LG_TELEM_AXE + 2u)  /* 94 */
#define TELEM_PERIODE_MS      20u       /* 50 Hz */
#define DELAI_COMM_PERDUE_MS  500u      /* silence : avertissement, la main garde sa position */
#define DELAI_ARRET_SILENCE_MS 3000u    /* silence : ARRET, seulement si l'ESP32 envoie des battements */

#define SYS_ARRET             0x01u
#define SYS_REARMEMENT        0x02u
#define SYS_REFERENCEMENT     0x03u
#define SYS_BATTEMENT         0x04u
#define SYS_REINITIALISATION  0x05u

/* Commandes deposees par la boucle principale pour la boucle 1 kHz */
#define CMD_ARRET             0x01u
#define CMD_REARMER           0x02u
#define CMD_REFERENCER        0x04u

/* Octet " fautes " de la telemetrie (bits 0..5 verrouilles jusqu'au rearmement) */
#define FAUTE_SF              0x01u     /* FLT d'un pilote G2 (PC13) */
#define FAUTE_SURINTENSITE    0x02u     /* calage / courant excessif */
#define FAUTE_SILENCE         0x04u     /* plus de battement de l'ESP32 */
#define FAUTE_ARRET_DEMANDE   0x08u     /* trame ARRET recue */
#define FAUTE_REF_ECHEC       0x10u     /* referencement trop long, ou reference perdue (emballement) */
#define FAUTE_OFFSET_CS       0x20u     /* decalage CS hors plage */
#define AVERT_COMM_PERDUE     0x40u     /* aucune trame depuis 500 ms (non verrouille) */
#define AVERT_NON_REFERENCE   0x80u     /* au moins un axe sans reference (non verrouille) */

/* Octet " drapeaux " de chaque axe */
#define AXE_REFERENCE         0x01u
#define AXE_LIMITE_COURANT    0x02u
#define AXE_CALAGE            0x04u
#define AXE_BUTEE             0x08u
#define AXE_SATURE            0x10u
#define AXE_EN_POSITION       0x20u
#define AXE_REF_EN_COURS      0x40u
#define AXE_ERREUR_ENC        0x80u     /* auriculaire : transition impossible depuis la trame precedente */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define BORNE(x, lo, hi)  (((x) < (lo)) ? (lo) : (((x) > (hi)) ? (hi) : (x)))
#define EN_BAS()          (MOT_EN_GPIO_Port->BSRR = (uint32_t)MOT_EN_Pin << 16U)
#define EN_HAUT()         (MOT_EN_GPIO_Port->BSRR = (uint32_t)MOT_EN_Pin)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;
TIM_HandleTypeDef htim9;
TIM_HandleTypeDef htim10;
TIM_HandleTypeDef htim11;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */
/* Cablage (source : .ioc / main.h) */
static const AxeMateriel AXES_HW[NB_AXES] = {
  /* pouce       */ { &htim1,  TIM_CHANNEL_1, DIR_POUCE_GPIO_Port,       DIR_POUCE_Pin,       &htim2, true  },
  /* index       */ { &htim1,  TIM_CHANNEL_2, DIR_INDEX_GPIO_Port,       DIR_INDEX_Pin,       &htim3, false },
  /* majeur      */ { &htim1,  TIM_CHANNEL_3, DIR_MAJEUR_GPIO_Port,      DIR_MAJEUR_Pin,      &htim4, false },
  /* annulaire   */ { &htim10, TIM_CHANNEL_1, DIR_ANNULAIRE_GPIO_Port,   DIR_ANNULAIRE_Pin,   &htim5, true  },
  /* auriculaire */ { &htim11, TIM_CHANNEL_1, DIR_AURICULAIRE_GPIO_Port, DIR_AURICULAIRE_Pin, NULL,   false },
};

/* Calibrage par axe : a verifier au banc (T-01 encodeurs, T-10 sens moteur, n_ouvert mesure) */
/* Pouce et index sont montes de l'autre cote de la main : leur polarite DIR est inversee
 * (u > 0 ouvre toujours le doigt ; DIR haut ouvre majeur/annulaire/auriculaire, DIR bas ouvre
 * pouce/index).
 * Sens brut des encodeurs mesure avec DIR bas (banc du 2026-12-15, 3 essais) : pouce, index et
 * majeur decomptent, annulaire et auriculaire comptent. SIGNE_ENC en decoule pour que
 * l'ouverture donne une position croissante : inverser SIGNE_MOTEUR d'un axe impose
 * d'inverser aussi son SIGNE_ENC, sinon la boucle de position s'emballe. */
/*                                           pouce index majeur annul. auric. */
static const int8_t  SIGNE_MOTEUR[NB_AXES] = { -1,   -1,   +1,    +1,    +1 };
static const int8_t  SIGNE_ENC[NB_AXES]    = { -1,   -1,   +1,    -1,    -1 };
static const int32_t N_OUVERT[NB_AXES]     = { 1244, 1244, 1244, 1244, 1244 };

/* Impulsions depuis la position fermee pour 0..100 % d'ouverture.
 * Le palonnier est au milieu au repos et tourne de ~50 deg de chaque cote (mesure approximative
 * de l'utilisateur, 2026-12-15) : 100 deg = 1244 impulsions, position de base = 50 % = 622.
 * Ouverture % proportionnelle au deplacement des biellettes :
 * theta = asin((2p/100 - 1) x sin 50 deg), N = (theta + 50 deg) / (360 deg / 4480).
 * Remplace 38,5 deg / 479 impulsions du cahier section 5.4. */
static const int16_t TABLE_OUVERTURE[101] = {
     0,   17,   33,   49,   65,   80,   95,  109,  124,  138,  152,  166,  179,  192,
   206,  219,  232,  244,  257,  269,  282,  294,  306,  318,  330,  342,  354,  365,
   377,  389,  400,  412,  423,  434,  446,  457,  468,  479,  490,  501,  513,  524,
   535,  546,  557,  568,  578,  589,  600,  611,  622,  633,  644,  655,  666,  677,
   688,  699,  710,  721,  732,  743,  754,  765,  776,  788,  799,  810,  821,  833,
   844,  856,  867,  879,  891,  902,  914,  926,  938,  950,  963,  975,  988, 1000,
  1013, 1026, 1039, 1052, 1065, 1079, 1093, 1106, 1121, 1135, 1150, 1165, 1180, 1195,
  1211, 1228, 1244
};

static Axe axes[NB_AXES];

/* Machine a etats (ecrite par la boucle 1 kHz) */
static volatile EtatMain etat = ETAT_INIT;
static volatile uint8_t  fautes;
static uint32_t ms_dans_etat;
static float    offset_somme[NB_AXES];
static bool     comm_perdue = true;

/* Faute SF : PC13 lu au debut et apres les mesures de chaque periode 1 kHz (bas seulement
 * si les deux lectures le sont : la boucle est synchrone du PWM 20 kHz). Le score monte de 1
 * si bas, descend de 1 si haut ; faute a SF_CONFIRMATION_MS. L'EXTI ne fait que compter les
 * fronts descendants. sf_fronts et sf_bas_max_ms : diagnostic, a lire au debogueur. */
static uint8_t           sf_score;
static uint32_t          sf_bas_suite_ms;  /* duree du niveau bas en cours */
static volatile uint32_t sf_bas_max_ms;    /* plus longue duree basse depuis le reset, hors ARRET */
static volatile uint32_t sf_fronts;
static volatile bool init_reveil = true;   /* fenetre de reveil des pilotes : FLT ignore */

/* ADC1 IN4..IN8 en DMA circulaire : [scan0: c0 c1 c2 c3 c4][scan1: ...] */
static volatile uint16_t adc_tampon[ADC_TAILLE];

/* Encodeur de l'auriculaire (PB10 = A, PB12 = B), decodage x4 par EXTI */
static volatile int32_t  enc5_position;
static volatile uint32_t enc5_erreurs;
static volatile uint8_t  enc5_etat;
static int32_t           enc5_prec;
/* index = (ancien << 2) | nouveau ; sequence +1 : 00 -> 01 -> 11 -> 10 -> 00 */
static const int8_t QDEC[16] = { 0, +1, -1, 0,  -1, 0, 0, +1,  +1, 0, 0, -1,  0, -1, +1, 0 };

/* Echanges boucle principale -> boucle 1 kHz */
static volatile uint8_t  consigne_pct[NB_AXES];
static volatile bool     consigne_nouvelle;
static volatile uint8_t  cmd_systeme;      /* bits CMD_* */
static volatile uint32_t dernier_rx_ms;
static volatile bool     battement_actif;  /* passe a vrai au premier BATTEMENT recu */
static volatile uint8_t  dernier_seq_rx;

/* Echanges boucle 1 kHz -> boucle principale */
static Instantane        instantane;
static volatile uint32_t duree_max_cycles;

/* UART */
static uint8_t  rx_tampon[RX_TAILLE];
static uint16_t rx_lu;
static uint8_t  trame[LG_TRAME_MAX];
static uint8_t  trame_lg;
static uint8_t  tx_tampon[LG_TELEMETRIE];
static uint8_t  tx_seq;
static uint32_t dernier_tx_ms;
static uint32_t enc5_erreurs_vues;
static uint32_t trames_ok, trames_rejetees;  /* diagnostic (debogueur) */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM9_Init(void);
static void MX_TIM10_Init(void);
static void MX_TIM11_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void     axes_initialiser(void);
static void     boucle_1khz(void);
static void     uart_traiter_rx(void);
static void     envoyer_telemetrie(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ===========================================================================
 *  Utilitaires
 * =========================================================================== */

static uint16_t crc16_ccitt(const uint8_t *d, size_t n)
{
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++)
      c = (c & 0x8000u) ? (uint16_t)((c << 1) ^ 0x1021u) : (uint16_t)(c << 1);
  }
  return c;
}

static inline float absf(float x) { return (x < 0.0f) ? -x : x; }

static inline void ecrire_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void ecrire_u32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static inline int16_t sature_i16(float v)
{
  if (v > 32767.0f)  return 32767;
  if (v < -32768.0f) return -32768;
  return (int16_t)v;
}

/* % d'ouverture (0..100) -> impulsions depuis la position fermee */
static int32_t pct_vers_imp(const Axe *a, uint8_t pct)
{
  if (pct > 100u) pct = 100u;
  return ((int32_t)TABLE_OUVERTURE[pct] * a->n_ouvert + N_OUVERT_NOMINAL / 2) / N_OUVERT_NOMINAL;
}

/* impulsions ->  pour-mille d'ouverture (0..1000), inverse de la table par interpolation */
static int16_t imp_vers_pm(int32_t imp, int32_t n_ouvert)
{
  if (n_ouvert <= 0) return 0;
  float n = (float)imp * (float)N_OUVERT_NOMINAL / (float)n_ouvert;
  if (n <= 0.0f) return 0;
  if (n >= (float)TABLE_OUVERTURE[100]) return 1000;
  int bas = 0, haut = 100;                       /* TABLE[bas] <= n < TABLE[haut] */
  while (haut - bas > 1) {
    int m = (bas + haut) / 2;
    if ((float)TABLE_OUVERTURE[m] <= n) bas = m; else haut = m;
  }
  float t = (n - (float)TABLE_OUVERTURE[bas]) / (float)(TABLE_OUVERTURE[haut] - TABLE_OUVERTURE[bas]);
  return (int16_t)(((float)bas + t) * 10.0f + 0.5f);
}

/* ===========================================================================
 *  Sorties moteur - seule la boucle 1 kHz (et la coupure d'urgence) les ecrit
 * =========================================================================== */

static void axe_ecrire_pwm(uint32_t i, float u)
{
  const AxeMateriel *hw = &AXES_HW[i];
  float um = u * (float)axes[i].signe_moteur;
  /* A u = 0, DIR n'est pas touche : evite que les 5 DIR basculent ensemble (parasites sur SF) */
  if (um > 0.0f)      HAL_GPIO_WritePin(hw->port_dir, hw->pin_dir, GPIO_PIN_SET);
  else if (um < 0.0f) HAL_GPIO_WritePin(hw->port_dir, hw->pin_dir, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(hw->htim_pwm, hw->canal_pwm, (uint32_t)(absf(um) * PWM_PLEIN + 0.5f));
}

/* Applique une commande u dans [-1, 1] (+ = ouverture) : bornee, montee en rampe.
 * La baisse de |u| est immediate ; un changement de sens repart de 0. */
static void axe_sortie(uint32_t i, float u)
{
  Axe *a = &axes[i];
  u = BORNE(u, -PWM_MAX, PWM_MAX);
  float base = (u * a->u > 0.0f) ? a->u : 0.0f;
  if (absf(u) > absf(base)) {
    if (u > base + RAMPE_PAR_MS) u = base + RAMPE_PAR_MS;
    if (u < base - RAMPE_PAR_MS) u = base - RAMPE_PAR_MS;
  }
  a->u = u;
  if (absf(u) >= PWM_MAX - 1e-3f) a->drapeaux |= AXE_SATURE;
  axe_ecrire_pwm(i, u);
}

/* PWM 0 = frein sur le G2 ; EN bas = sorties coupees sur les 5 pilotes */
static void moteurs_couper(void)
{
  EN_BAS();
  for (uint32_t i = 0; i < NB_AXES; i++) {
    axes[i].u = 0.0f;
    __HAL_TIM_SET_COMPARE(AXES_HW[i].htim_pwm, AXES_HW[i].canal_pwm, 0u);
    HAL_GPIO_WritePin(AXES_HW[i].port_dir, AXES_HW[i].pin_dir, GPIO_PIN_RESET);
  }
}

static void moteurs_freiner(void)
{
  for (uint32_t i = 0; i < NB_AXES; i++) {
    axes[i].u = 0.0f;
    __HAL_TIM_SET_COMPARE(AXES_HW[i].htim_pwm, AXES_HW[i].canal_pwm, 0u);
  }
}

/* ===========================================================================
 *  Machine a etats
 * =========================================================================== */

static void passer_etat(EtatMain e)
{
  etat = e;
  ms_dans_etat = 0;
  for (uint32_t i = 0; i < NB_AXES; i++) {
    axes[i].pid.integrale = 0.0f;
    axes[i].ms_calage = 0;
  }
}

static void declencher_arret(uint8_t faute)
{
  moteurs_couper();
  fautes |= faute;
  for (uint32_t i = 0; i < NB_AXES; i++) {
    if (axes[i].ref == REF_EN_COURS) axes[i].ref = REF_AUCUN;
    axes[i].drapeaux &= (uint8_t)~AXE_REF_EN_COURS;
  }
  passer_etat(ETAT_ARRET);
}

static bool tous_references(void)
{
  for (uint32_t i = 0; i < NB_AXES; i++)
    if (axes[i].ref != REF_FAIT) return false;
  return true;
}

/* Retire la reference des axes dont la position est hors de la course possible : encodeur ou
 * moteur inverse, tendon lache, arbre tourne moteurs coupes. Sans cela, la cible bornee a
 * [0, n_ouvert] donnerait un grand ecart, donc un moteur a pleine puissance sans consigne. */
static bool retirer_references_impossibles(void)
{
  bool perdue = false;
  for (uint32_t i = 0; i < NB_AXES; i++) {
    Axe *a = &axes[i];
    if (a->position >= -MARGE_FUITE_IMP && a->position <= a->n_ouvert + MARGE_FUITE_IMP) continue;
    if (a->ref == REF_FAIT) perdue = true;
    a->ref = REF_AUCUN;
    a->drapeaux &= (uint8_t)~AXE_REFERENCE;     /* drapeau absent = axe en cause */
  }
  return perdue;
}

/* Entree en SUIVI : chaque axe garde sa position actuelle (pas de saut) */
static void entrer_suivi(void)
{
  for (uint32_t i = 0; i < NB_AXES; i++)
    axes[i].cible = axes[i].position;
  consigne_nouvelle = false;
  passer_etat(ETAT_SUIVI);
}

static void commencer_referencement(void)
{
  for (uint32_t i = 0; i < NB_AXES; i++) {
    Axe *a = &axes[i];
    a->ref = REF_EN_COURS;
    a->ms_ref = 0;
    a->ms_ref_courant = 0;
    a->ms_immobile = 0;
    a->pos_immobile = a->position;
    a->vitesse_max_ref = 0.0f;
    a->pos_depart_ref  = a->position;
    a->drapeaux &= (uint8_t)~AXE_REFERENCE;
  }
  passer_etat(ETAT_REFERENCEMENT);
}

/* INIT : EN haut + PWM 0, attente du reveil, controle de FLT, mesure des decalages CS */
static void etape_init(void)
{
  if (ms_dans_etat == 1u) {
    moteurs_freiner();
    init_reveil = true;
    EN_HAUT();
    for (uint32_t i = 0; i < NB_AXES; i++) offset_somme[i] = 0.0f;
    return;
  }
  if (ms_dans_etat <= INIT_REVEIL_MS) {
    if (ms_dans_etat == INIT_REVEIL_MS) {
      init_reveil = false;                      /* SF surveille par la boucle a partir d'ici */
      sf_score = 0;
      sf_bas_suite_ms = 0;
    }
    return;
  }
  for (uint32_t i = 0; i < NB_AXES; i++) offset_somme[i] += axes[i].cs_mv;
  if (ms_dans_etat < INIT_REVEIL_MS + INIT_OFFSET_MS) return;

  for (uint32_t i = 0; i < NB_AXES; i++) {
    float off = offset_somme[i] / (float)INIT_OFFSET_MS;
    if (off > OFFSET_CS_MAX_MV) { declencher_arret(FAUTE_OFFSET_CS); return; }
    axes[i].offset_mv  = off;
    axes[i].courant_ma = 0.0f;
  }
  (void)retirer_references_impossibles();
  if (tous_references())       entrer_suivi();      /* apres un rearmement : maintien sur place */
  else if (REF_AUTO_DEMARRAGE) commencer_referencement();
  else                         passer_etat(ETAT_ATTENTE_REF);
}

/* Vrai si le doigt est freine (butee, blocage) : nettement plus lent que sa plus haute vitesse
 * du referencement en cours, ou jamais vraiment demarre (deja en butee). */
static bool ref_ralenti(const Axe *a)
{
  return (a->vitesse_max_ref < REF_VITESSE_MIN) ||
         (absf(a->vitesse) < REF_RALENTI * a->vitesse_max_ref);
}

/* REFERENCEMENT : chaque doigt se ferme lentement ; hausse du courant ou blocage -> position 0.
 * Le courant seul ne suffit pas : l'estime (CS / rapport cyclique, x4 a 25 %) amplifie tout
 * decalage de masse (banc du 2026-12-02 : pouce a ~2,4 A estimes en tournant librement).
 * Une vraie butee freine le doigt : on exige donc aussi |vitesse| < REF_RALENTI x la vitesse
 * la plus haute atteinte, sauf si le doigt n'a jamais demarre (deja en butee). */
static void etape_referencement(void)
{
  for (uint32_t i = 0; i < NB_AXES; i++) {
    Axe *a = &axes[i];
    if (a->ref != REF_EN_COURS) { axe_sortie(i, 0.0f); continue; }

    a->drapeaux |= AXE_REF_EN_COURS;
    a->ms_ref++;
    axe_sortie(i, -REF_PWM);

    float v = absf(a->vitesse);
    if (v > a->vitesse_max_ref) a->vitesse_max_ref = v;   /* suivi aussi pendant le masquage */

    if (a->ms_ref < REF_MASQUAGE_MS) {        /* courant de demarrage ignore */
      a->pos_immobile = a->position;
      continue;
    }
    if (a->courant_ma > REF_COURANT_MA && ref_ralenti(a)) a->ms_ref_courant++;
    else                                                  a->ms_ref_courant = 0;

    int32_t dp = a->position - a->pos_immobile;
    if (dp > REF_IMMOBILE_IMP || dp < -REF_IMMOBILE_IMP) { a->pos_immobile = a->position; a->ms_immobile = 0; }
    else                                                   a->ms_immobile++;

    if (a->ms_ref_courant >= REF_DUREE_COURANT_MS || a->ms_immobile >= REF_IMMOBILE_MS) {
      axe_sortie(i, 0.0f);
      a->position = 0;
      a->cible    = 0;
      a->ref      = REF_FAIT;
      a->drapeaux = (uint8_t)((a->drapeaux & ~AXE_REF_EN_COURS) | AXE_REFERENCE);
    } else if (a->ms_ref >= REF_TIMEOUT_MS ||
               a->position - a->pos_depart_ref >  REF_COURSE_MAX_IMP ||
               a->position - a->pos_depart_ref < -REF_COURSE_MAX_IMP) {
      declencher_arret(FAUTE_REF_ECHEC);
      return;
    }
  }
  if (tous_references()) entrer_suivi();
}

/* PID de position : derivee sur la vitesse mesuree, integrale bornee et gelee en saturation */
static float pid_pas(Pid *p, float erreur, float vitesse, bool geler)
{
  float u = p->kp * erreur + p->integrale - p->kd * vitesse;
  bool sature = (u > PWM_MAX && erreur > 0.0f) || (u < -PWM_MAX && erreur < 0.0f);
  if (!sature && !geler) {
    p->integrale += p->ki * erreur * DT_BOUCLE;
    p->integrale  = BORNE(p->integrale, -p->i_max, p->i_max);
  }
  return u;
}

/* SUIVI : PID vers la consigne, limite par le courant CS et les butees logicielles */
static void etape_suivi_axe(uint32_t i)
{
  Axe *a = &axes[i];
  int32_t cible  = BORNE(a->cible, 0, a->n_ouvert);
  int32_t erreur = cible - a->position;
  bool limite    = (a->courant_ma > COURANT_LIMITE_MA);
  float u;

  if (erreur <= BANDE_MORTE_IMP && erreur >= -BANDE_MORTE_IMP) {
    a->pid.integrale = 0.0f;
    u = 0.0f;                                   /* PWM 0 = frein : le reducteur 70:1 tient */
    a->drapeaux |= AXE_EN_POSITION;
  } else {
    u = pid_pas(&a->pid, (float)erreur, a->vitesse, limite);
  }

  if (limite) {                                 /* regulation par le courant : on reduit la poussee */
    u *= COURANT_LIMITE_MA / a->courant_ma;
    a->drapeaux |= AXE_LIMITE_COURANT;
  }

  if ((a->position > a->n_ouvert + MARGE_BUTEE_IMP && u > 0.0f) ||
      (a->position < -MARGE_BUTEE_IMP && u < 0.0f)) {
    u = 0.0f;                                   /* seul le retour vers la course est permis */
    a->drapeaux |= AXE_BUTEE;
  }
  axe_sortie(i, u);
}

/* Calage : courant au-dessus du seuil trop longtemps -> ARRET de toute la main.
 * En referencement, l'estime (CS / 0,25) depasse le seuil en tournant librement (banc du
 * 2026-12-15 : pouce 3 a 4,5 A estimes a 1500 imp/s, ~1,4 A possible a 25 % sous 12 V). On exige
 * donc aussi que le doigt soit ralenti, apres le masquage : un doigt deja en butee doit finir
 * son referencement (330 ms) avant que le calage ne compte. */
static bool verifier_calage(void)
{
  for (uint32_t i = 0; i < NB_AXES; i++) {
    Axe *a = &axes[i];
    bool ignorer = (etat == ETAT_REFERENCEMENT)
                 ? (a->ms_ref < REF_MASQUAGE_MS || !ref_ralenti(a))
                 : (absf(a->vitesse) > CALAGE_VITESSE_MAX);
    if (a->courant_ma > COURANT_CALAGE_MA && !ignorer) {
      if (++a->ms_calage >= DUREE_CALAGE_MS) {
        a->drapeaux |= AXE_CALAGE;
        declencher_arret(FAUTE_SURINTENSITE);
        return true;
      }
    } else {
      a->ms_calage = 0;
    }
  }
  return false;
}

/* ===========================================================================
 *  Acquisition
 * =========================================================================== */

static void lire_encodeurs(void)
{
  for (uint32_t i = 0; i < NB_AXES; i++) {
    const AxeMateriel *hw = &AXES_HW[i];
    Axe *a = &axes[i];
    int32_t d;
    if (hw->htim_enc != NULL) {
      uint32_t cnt = __HAL_TIM_GET_COUNTER(hw->htim_enc);
      d = hw->enc_32bits ? (int32_t)(cnt - a->cnt_prec)
                         : (int32_t)(int16_t)(uint16_t)(cnt - a->cnt_prec);
      a->cnt_prec = cnt;
    } else {
      int32_t p = enc5_position;                /* lecture 32 bits alignee : atomique */
      d = p - enc5_prec;
      enc5_prec = p;
    }
    d *= a->signe_enc;
    a->position += d;
    a->vitesse  += FILTRE_VITESSE * ((float)d / DT_BOUCLE - a->vitesse);
  }
}

/* Moyenne des ADC_NB_SCANS derniers balayages -> mV, puis courant estime.
 * CS n'est valide que pendant la phase de conduite du PWM : la moyenne vaut
 * ~ rapport cyclique x courant, d'ou la division (bornee) par |u|.
 * Le decalage de ~ 50 mV n'existe lui aussi qu'en conduite : en frein CS est bas. offset_mv,
 * mesure en frein (INIT), peut donc valoir ~ 0 ; la part de decalage qu'il ne contient pas
 * est retiree au prorata du rapport cyclique, sinon l'estime est trop haut de 1250 mA. */
static void lire_courants(void)
{
  uint32_t somme[ADC_NB_CANAUX] = { 0 };
  for (uint32_t k = 0; k < ADC_TAILLE; k++)
    somme[k % ADC_NB_CANAUX] += adc_tampon[k];

  for (uint32_t i = 0; i < NB_AXES; i++) {
    Axe *a = &axes[i];
    a->cs_mv = (float)somme[i] * (MV_PAR_PAS / (float)ADC_NB_SCANS);
    float rapport  = absf(a->u);
    float manquant = OFFSET_DEFAUT_MV - a->offset_mv;   /* decalage de conduite absent au repos */
    if (manquant < 0.0f) manquant = 0.0f;
    float mesure = (a->cs_mv - a->offset_mv - rapport * manquant) * MA_PAR_MV;
    if (mesure < 0.0f) mesure = 0.0f;
    float estime  = 0.0f;
    if (rapport > 0.0f)
      estime = mesure / ((rapport > CS_RAPPORT_MIN) ? rapport : CS_RAPPORT_MIN);
    /* Meme bloque, le moteur ne peut pas tirer plus que rapport x 5,5 A : le surplus est du bruit
     * de masse amplifie par 1/rapport, qui bridait la poussee en SUIVI et donnait de faux calages. */
    if (estime > rapport * COURANT_BLOQUE_MA) estime = rapport * COURANT_BLOQUE_MA;
    a->courant_ma += FILTRE_COURANT * (estime - a->courant_ma);
  }
}

static bool sf_est_bas(void)
{
  return HAL_GPIO_ReadPin(MOT_SF_GPIO_Port, MOT_SF_Pin) == GPIO_PIN_RESET;
}

/* Filtre de SF, une fois par periode. Rend true quand la faute est confirmee. */
static bool filtrer_sf(bool bas)
{
  if (!bas) {
    sf_bas_suite_ms = 0;
    if (sf_score > 0u) sf_score--;
    return false;
  }
  if (++sf_bas_suite_ms > sf_bas_max_ms) sf_bas_max_ms = sf_bas_suite_ms;
  if (++sf_score < SF_CONFIRMATION_MS) return false;
  sf_score = 0;
  sf_bas_suite_ms = 0;
  return true;
}

/* ===========================================================================
 *  Boucle de commande 1 kHz (TIM9, priorite 1)
 * =========================================================================== */

static void boucle_1khz(void)
{
  uint32_t t0 = DWT->CYCCNT;
  bool sf_bas_debut = sf_est_bas();

  for (uint32_t i = 0; i < NB_AXES; i++)
    axes[i].drapeaux &= (uint8_t)(AXE_REFERENCE | AXE_CALAGE | AXE_REF_EN_COURS);

  /* 1-2. Mesures */
  lire_encodeurs();
  lire_courants();

  /* 3. Evenements asynchrones et protections */
  uint8_t cmd = cmd_systeme;                    /* la boucle principale ne peut pas nous interrompre */
  cmd_systeme = 0;

  if (etat != ETAT_ARRET && !init_reveil) {
    bool sf_bas_fin = sf_est_bas();             /* quelques us apres la lecture du debut */
    if (filtrer_sf(sf_bas_debut && sf_bas_fin)) declencher_arret(FAUTE_SF);
  } else {
    sf_score = 0;
    sf_bas_suite_ms = 0;
  }
  if ((cmd & CMD_ARRET) != 0u)
    declencher_arret(FAUTE_ARRET_DEMANDE);

  uint32_t silence = HAL_GetTick() - dernier_rx_ms;
  comm_perdue = (silence > DELAI_COMM_PERDUE_MS);
  if (battement_actif && silence > DELAI_ARRET_SILENCE_MS &&
      (etat == ETAT_SUIVI || etat == ETAT_REFERENCEMENT))
    declencher_arret(FAUTE_SILENCE);

  /* 4-5. Commande selon l'etat */
  ms_dans_etat++;
  switch (etat) {
  case ETAT_INIT:
    etape_init();
    break;

  case ETAT_ATTENTE_REF:
    for (uint32_t i = 0; i < NB_AXES; i++) axe_sortie(i, 0.0f);
    if ((cmd & CMD_REFERENCER) != 0u) commencer_referencement();
    break;

  case ETAT_REFERENCEMENT:
    if (!verifier_calage()) etape_referencement();
    break;

  case ETAT_SUIVI:
    if ((cmd & CMD_REFERENCER) != 0u) { commencer_referencement(); break; }
    if (consigne_nouvelle) {
      consigne_nouvelle = false;
      for (uint32_t i = 0; i < NB_AXES; i++)
        axes[i].cible = pct_vers_imp(&axes[i], consigne_pct[i]);
    }
    if (verifier_calage()) break;
    if (retirer_references_impossibles()) { declencher_arret(FAUTE_REF_ECHEC); break; }
    for (uint32_t i = 0; i < NB_AXES; i++) etape_suivi_axe(i);
    break;

  case ETAT_ARRET:
  default:
    moteurs_couper();                           /* reecrit a chaque periode : rien ne releve EN */
    if ((cmd & CMD_REARMER) != 0u) {
      fautes = 0;
      for (uint32_t i = 0; i < NB_AXES; i++) axes[i].drapeaux &= (uint8_t)~AXE_CALAGE;
      passer_etat(ETAT_INIT);
    }
    break;
  }
  if (etat != ETAT_SUIVI) consigne_nouvelle = false;   /* consignes ignorees hors SUIVI */

  /* 6. Instantane pour la telemetrie */
  uint8_t f = fautes;
  if (comm_perdue)         f |= AVERT_COMM_PERDUE;
  if (!tous_references())  f |= AVERT_NON_REFERENCE;
  instantane.etat   = (uint8_t)etat;
  instantane.fautes = f;
  for (uint32_t i = 0; i < NB_AXES; i++) {
    const Axe *a = &axes[i];
    InstantaneAxe *s = &instantane.axe[i];
    s->position   = a->position;
    s->cible      = a->cible;
    s->n_ouvert   = a->n_ouvert;
    s->cs_mv      = (uint16_t)(a->cs_mv + 0.5f);
    s->courant_ma = sature_i16(a->courant_ma);
    s->pwm_pm     = sature_i16(a->u * 1000.0f);
    s->drapeaux   = a->drapeaux;
  }

  uint32_t duree = DWT->CYCCNT - t0;
  if (duree > duree_max_cycles) duree_max_cycles = duree;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM9) boucle_1khz();
}

/* ===========================================================================
 *  EXTI15_10 (priorite 0) : faute SF (PC13) et encodeur auriculaire (PB10/PB12)
 * =========================================================================== */

static void enc_auriculaire_isr(void)
{
  uint32_t idr = ENC_A_AURICULAIRE_GPIO_Port->IDR;   /* une seule lecture pour A et B */
  uint8_t ab = (uint8_t)((((idr >> 10) & 1u) << 1) | ((idr >> 12) & 1u));
  uint8_t i  = (uint8_t)((enc5_etat << 2) | ab);
  if (i == 3u || i == 6u || i == 9u || i == 12u) enc5_erreurs++;   /* deux voies ont change */
  enc5_position += QDEC[i];
  enc5_etat = ab;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  switch (GPIO_Pin) {
  case MOT_SF_Pin:
    sf_fronts++;                                /* diagnostic seulement : la boucle 1 kHz confirme */
    break;
  case ENC_A_AURICULAIRE_Pin:
  case ENC_B_AURICULAIRE_Pin:
    enc_auriculaire_isr();
    break;
  default:
    break;
  }
}

/* ===========================================================================
 *  UART : reception DMA circulaire analysee dans la boucle principale
 * =========================================================================== */

static uint8_t longueur_trame(uint8_t type)
{
  switch (type) {
  case TYPE_CONSIGNE: return LG_CONSIGNE;
  case TYPE_SYSTEME:  return LG_SYSTEME;
  default:            return 0u;
  }
}

/* REINITIALISATION : equivalent du bouton NRST. Interruptions coupees d'abord pour que la
 * boucle 1 kHz ne puisse pas relever EN entre la coupure et le reset ; au redemarrage le
 * micrologiciel repart en INIT, positions a 0, aucune reference, fautes effacees. */
static void reinitialiser(void)
{
  __disable_irq();
  moteurs_couper();
  NVIC_SystemReset();
}

static void deposer_commande(uint8_t bits)
{
  __disable_irq();
  cmd_systeme |= bits;
  __enable_irq();
}

/* Trame au CRC valide : vrai si son contenu est accepte */
static bool traiter_trame(const uint8_t *t)
{
  switch (t[1]) {
  case TYPE_CONSIGNE:
    for (uint32_t i = 0; i < NB_AXES; i++)
      if (t[2 + i] > 100u) return false;        /* bornes : toute la trame est rejetee */
    for (uint32_t i = 0; i < NB_AXES; i++) consigne_pct[i] = t[2 + i];
    consigne_nouvelle = true;
    dernier_seq_rx = t[7];
    break;

  case TYPE_SYSTEME:
    switch (t[2]) {
    case SYS_ARRET:         deposer_commande(CMD_ARRET);      break;
    case SYS_REARMEMENT:    deposer_commande(CMD_REARMER);    break;
    case SYS_REFERENCEMENT: deposer_commande(CMD_REFERENCER); break;
    case SYS_BATTEMENT:     battement_actif = true;           break;
    case SYS_REINITIALISATION: reinitialiser();               break;   /* ne revient pas */
    default:                return false;
    }
    /* dernier_seq_rx ne suit que les consignes 0x02 : accuse de consigne fiable */
    break;

  default:
    return false;
  }
  dernier_rx_ms = HAL_GetTick();
  return true;
}

static void trame_decaler(uint8_t n)
{
  memmove(trame, trame + n, (size_t)(trame_lg - n));
  trame_lg = (uint8_t)(trame_lg - n);
}

/* Analyseur : 0xAA, type connu, longueur fixe, CRC. En cas d'echec on jette
 * un seul octet et on recherche la synchro suivante (0xAA peut apparaitre dans seq/CRC). */
static void analyser_octet(uint8_t o)
{
  trame[trame_lg++] = o;
  while (trame_lg > 0u) {
    if (trame[0] != TRAME_SYNCHRO) { trame_decaler(1); continue; }
    if (trame_lg < 2u) return;
    uint8_t lg = longueur_trame(trame[1]);
    if (lg == 0u) { trames_rejetees++; trame_decaler(1); continue; }
    if (trame_lg < lg) return;
    uint16_t crc_recu = (uint16_t)(trame[lg - 2u] | ((uint16_t)trame[lg - 1u] << 8));
    if (crc_recu == crc16_ccitt(trame, lg - 2u) && traiter_trame(trame)) {
      trames_ok++;
      trame_decaler(lg);
    } else {
      trames_rejetees++;
      trame_decaler(1);
    }
  }
}

static void uart_traiter_rx(void)
{
  /* Une erreur UART (bruit, trame, debordement) arrete la reception DMA : on la relance */
  if (huart2.RxState != HAL_UART_STATE_BUSY_RX) {
    trame_lg = 0;
    rx_lu = 0;
    if (HAL_UART_Receive_DMA(&huart2, rx_tampon, RX_TAILLE) != HAL_OK) return;
  }
  uint16_t ecrit = (uint16_t)(RX_TAILLE - __HAL_DMA_GET_COUNTER(huart2.hdmarx));
  if (ecrit >= RX_TAILLE) ecrit = 0;
  while (rx_lu != ecrit) {
    analyser_octet(rx_tampon[rx_lu]);
    rx_lu = (uint16_t)((rx_lu + 1u) % RX_TAILLE);
  }
}

/* Telemetrie 0x10 (format en tete de fichier), emise en interruption, sans attente */
static void envoyer_telemetrie(void)
{
  if (huart2.gState != HAL_UART_STATE_READY) return;   /* trame precedente pas finie : on saute */

  Instantane s;
  __disable_irq();
  memcpy(&s, &instantane, sizeof s);
  uint32_t cycles = duree_max_cycles;
  duree_max_cycles = 0;
  __enable_irq();

  uint32_t err5 = enc5_erreurs;
  bool erreur_enc5 = (err5 != enc5_erreurs_vues);
  enc5_erreurs_vues = err5;

  uint8_t *t = tx_tampon;
  t[0] = TRAME_SYNCHRO;
  t[1] = TYPE_TELEMETRIE;
  t[2] = tx_seq++;
  t[3] = s.etat;
  t[4] = s.fautes;
  t[5] = dernier_seq_rx;
  ecrire_u32(&t[6], HAL_GetTick());
  ecrire_u16(&t[10], (uint16_t)(cycles / (SystemCoreClock / 1000000u)));

  for (uint32_t i = 0; i < NB_AXES; i++) {
    const InstantaneAxe *a = &s.axe[i];
    uint8_t *p = &t[LG_ENTETE_TELEM + i * LG_TELEM_AXE];
    uint8_t drapeaux = a->drapeaux;
    if (i == 4u && erreur_enc5) drapeaux |= AXE_ERREUR_ENC;
    p[0] = (uint8_t)i;
    ecrire_u32(&p[1], (uint32_t)a->position);
    ecrire_u16(&p[5], (uint16_t)imp_vers_pm(a->position, a->n_ouvert));
    ecrire_u16(&p[7], (uint16_t)imp_vers_pm(a->cible, a->n_ouvert));
    ecrire_u16(&p[9], a->cs_mv);
    ecrire_u16(&p[11], (uint16_t)a->courant_ma);
    ecrire_u16(&p[13], (uint16_t)a->pwm_pm);
    p[15] = drapeaux;
  }
  ecrire_u16(&t[LG_TELEMETRIE - 2u], crc16_ccitt(t, LG_TELEMETRIE - 2u));

  (void)HAL_UART_Transmit_IT(&huart2, t, LG_TELEMETRIE);
}

/* ===========================================================================
 *  Initialisation des axes
 * =========================================================================== */

static void axes_initialiser(void)
{
  memset(axes, 0, sizeof axes);
  for (uint32_t i = 0; i < NB_AXES; i++) {
    Axe *a = &axes[i];
    a->signe_enc    = SIGNE_ENC[i];
    a->signe_moteur = SIGNE_MOTEUR[i];
    a->n_ouvert     = N_OUVERT[i];
    a->offset_mv    = OFFSET_DEFAUT_MV;
    a->ref          = REF_AUCUN;
    a->pid.kp       = PID_KP;
    a->pid.ki       = PID_KI;
    a->pid.kd       = PID_KD;
    a->pid.i_max    = PID_I_MAX;
  }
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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_TIM9_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  MX_USART2_UART_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
  /* --- Etat sur d'abord : EN bas, PWM 0, DIR bas (deja poses par MX_GPIO_Init) --- */
  axes_initialiser();
  moteurs_couper();

  /* PWM 20 kHz, rapport cyclique 0 (TIM1 : MOE active par HAL_TIM_PWM_Start) */
  for (uint32_t i = 0; i < NB_AXES; i++)
    if (HAL_TIM_PWM_Start(AXES_HW[i].htim_pwm, AXES_HW[i].canal_pwm) != HAL_OK) Error_Handler();

  /* Encodeurs materiels TIM2..TIM5 (x4) */
  for (uint32_t i = 0; i < NB_AXES; i++) {
    if (AXES_HW[i].htim_enc == NULL) continue;
    if (HAL_TIM_Encoder_Start(AXES_HW[i].htim_enc, TIM_CHANNEL_ALL) != HAL_OK) Error_Handler();
    axes[i].cnt_prec = __HAL_TIM_GET_COUNTER(AXES_HW[i].htim_enc);
  }

  /* Encodeur logiciel de l'auriculaire : etat initial des voies A/B */
  __disable_irq();
  {
    uint32_t idr = ENC_A_AURICULAIRE_GPIO_Port->IDR;
    enc5_etat     = (uint8_t)((((idr >> 10) & 1u) << 1) | ((idr >> 12) & 1u));
    enc5_position = 0;
    enc5_erreurs  = 0;
    enc5_prec     = 0;
  }
  __enable_irq();

  /* ADC1 IN4..IN8 en continu, DMA2 Stream0 circulaire ; la boucle lit le tampon,
   * les interruptions mi-tampon / fin de tampon sont inutiles */
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_tampon, ADC_TAILLE) != HAL_OK) Error_Handler();
  __HAL_DMA_DISABLE_IT(&hdma_adc1, DMA_IT_HT | DMA_IT_TC);

  /* Reception UART en DMA circulaire (DMA1 Stream5) */
  if (HAL_UART_Receive_DMA(&huart2, rx_tampon, RX_TAILLE) != HAL_OK) Error_Handler();

  /* Compteur de cycles pour mesurer la duree de la boucle 1 kHz */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

  /* Boucle de commande 1 kHz : demarree en dernier */
  passer_etat(ETAT_INIT);
  if (HAL_TIM_Base_Start_IT(&htim9) != HAL_OK) Error_Handler();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uart_traiter_rx();

    uint32_t maintenant = HAL_GetTick();
    if (maintenant - dernier_tx_ms >= TELEM_PERIODE_MS) {
      dernier_tx_ms = maintenant;
      envoyer_telemetrie();
    }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV8;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 5;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = 4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = 5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 4799;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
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
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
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
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 6;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief TIM9 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM9_Init(void)
{

  /* USER CODE BEGIN TIM9_Init 0 */

  /* USER CODE END TIM9_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};

  /* USER CODE BEGIN TIM9_Init 1 */

  /* USER CODE END TIM9_Init 1 */
  htim9.Instance = TIM9;
  htim9.Init.Prescaler = 95;
  htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim9.Init.Period = 999;
  htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim9, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM9_Init 2 */

  /* USER CODE END TIM9_Init 2 */

}

/**
  * @brief TIM10 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM10_Init(void)
{

  /* USER CODE BEGIN TIM10_Init 0 */

  /* USER CODE END TIM10_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM10_Init 1 */

  /* USER CODE END TIM10_Init 1 */
  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 0;
  htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = 4799;
  htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim10, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM10_Init 2 */

  /* USER CODE END TIM10_Init 2 */
  HAL_TIM_MspPostInit(&htim10);

}

/**
  * @brief TIM11 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM11_Init(void)
{

  /* USER CODE BEGIN TIM11_Init 0 */

  /* USER CODE END TIM11_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM11_Init 1 */

  /* USER CODE END TIM11_Init 1 */
  htim11.Instance = TIM11;
  htim11.Init.Prescaler = 0;
  htim11.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim11.Init.Period = 4799;
  htim11.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim11.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim11) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim11) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim11, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM11_Init 2 */

  /* USER CODE END TIM11_Init 2 */
  HAL_TIM_MspPostInit(&htim11);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 4, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(MOT_EN_GPIO_Port, MOT_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, DIR_ANNULAIRE_Pin|DIR_AURICULAIRE_Pin|DIR_POUCE_Pin|DIR_INDEX_Pin
                          |DIR_MAJEUR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : MOT_SF_Pin */
  GPIO_InitStruct.Pin = MOT_SF_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MOT_SF_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MOT_EN_Pin */
  GPIO_InitStruct.Pin = MOT_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MOT_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DIR_ANNULAIRE_Pin DIR_AURICULAIRE_Pin DIR_POUCE_Pin DIR_INDEX_Pin
                           DIR_MAJEUR_Pin */
  GPIO_InitStruct.Pin = DIR_ANNULAIRE_Pin|DIR_AURICULAIRE_Pin|DIR_POUCE_Pin|DIR_INDEX_Pin
                          |DIR_MAJEUR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : ENC_A_AURICULAIRE_Pin ENC_B_AURICULAIRE_Pin */
  GPIO_InitStruct.Pin = ENC_A_AURICULAIRE_Pin|ENC_B_AURICULAIRE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  EN_BAS();                                     /* pilotes coupes avant de se bloquer */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

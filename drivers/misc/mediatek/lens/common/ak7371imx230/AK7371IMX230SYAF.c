/*
 * AK7371AF voice coil motor driver Shaitan and vibecoding edition
 *
 *
 */

#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/uaccess.h>
#include <linux/fs.h>

#include "lens_info.h"


#define AF_DRVNAME "AK7371IMX230SYAF"
#define AF_I2C_SLAVE_ADDR        0x18

#define AF_DEBUG
#ifdef AF_DEBUG
#define LOG_INF(format, args...) pr_debug(AF_DRVNAME " [%s] " format, __func__, ##args)
#else
#define LOG_INF(format, args...)
#endif


static struct i2c_client *g_pstAF_I2Cclient;
static int *g_pAF_Opened;
static spinlock_t *g_pAF_SpinLock;


static unsigned long g_u4AF_INF;
static unsigned long g_u4AF_MACRO = 1023;
static unsigned long g_u4TargetPosition;
static unsigned long g_u4CurrPosition;
static unsigned long g_u4AF_InitDone;
static struct work_struct af_init_work;


static int s4AF_ReadReg(u8 a_uAddr, u16 *a_pu2Result)
{
	int i4RetValue;
	u8 pBuff;
	
	if (g_pstAF_I2Cclient == NULL) return -ENODEV;

	g_pstAF_I2Cclient->addr = AF_I2C_SLAVE_ADDR >> 1;

	i4RetValue = i2c_master_send(g_pstAF_I2Cclient, &a_uAddr, 1);
	if (i4RetValue != 1)
		return -1;

	i4RetValue = i2c_master_recv(g_pstAF_I2Cclient, &pBuff, 1);
	if (i4RetValue != 1)
		return -1;

	*a_pu2Result = pBuff;
	return 0;
}

static int s4AF_WriteReg(u16 a_u2Addr, u16 a_u2Data)
{
	int i4RetValue;
	u8 puSendCmd[2] = { (u8)a_u2Addr, (u8)a_u2Data };

	if (g_pstAF_I2Cclient == NULL) return -ENODEV;

	g_pstAF_I2Cclient->addr = AF_I2C_SLAVE_ADDR >> 1;

	i4RetValue = i2c_master_send(g_pstAF_I2Cclient, puSendCmd, 2);
	if (i4RetValue != 2)
		return -1;

	return 0;
}

static inline int getAFInfo(__user stAF_MotorInfo *pstMotorInfo)
{
	stAF_MotorInfo stMotorInfo;

	stMotorInfo.u4MacroPosition = g_u4AF_MACRO;
	stMotorInfo.u4InfPosition = g_u4AF_INF;
	stMotorInfo.u4CurrentPosition = g_u4CurrPosition;
	stMotorInfo.bIsSupportSR = 1;
	stMotorInfo.bIsMotorMoving = (g_u4CurrPosition != g_u4TargetPosition) ? 1 : 0;
	stMotorInfo.bIsMotorOpen = (*g_pAF_Opened >= 1) ? 1 : 0;

	if (copy_to_user(pstMotorInfo, &stMotorInfo, sizeof(stAF_MotorInfo)))
		return -EFAULT;

	return 0;
}

static inline int setVCMPos(unsigned long a_u4Position)
{
	int i4RetValue;

	i4RetValue = s4AF_WriteReg(0x0, (u16)((a_u4Position >> 2) & 0xff));
	if (i4RetValue < 0)
		return -1;

	i4RetValue = s4AF_WriteReg(0x1, (u16)((a_u4Position & 0x3) << 6));
	if (i4RetValue < 0)
		return -1;

	return 0;
}

static inline int moveAF(unsigned long a_u4Position)
{
	int ret = 0;

	if ((a_u4Position > g_u4AF_MACRO) || (a_u4Position < g_u4AF_INF)) {
		LOG_INF("out of range\n");
		return -EINVAL;
	}

	if (*g_pAF_Opened == 1) {
		unsigned short InitPos, InitPosM, InitPosL;

		s4AF_WriteReg(0x02, 0x00);
		msleep(20);
		s4AF_ReadReg(0x0, &InitPosM);
		ret = s4AF_ReadReg(0x1, &InitPosL);
		InitPos = ((InitPosM & 0xFF) << 2) + ((InitPosL >> 6) & 0x3);

		if (ret == 0) {
			spin_lock(g_pAF_SpinLock);
			g_u4CurrPosition = (unsigned long)InitPos;
			spin_unlock(g_pAF_SpinLock);
		} else {
			spin_lock(g_pAF_SpinLock);
			g_u4CurrPosition = 0;
			spin_unlock(g_pAF_SpinLock);
		}

		spin_lock(g_pAF_SpinLock);
		*g_pAF_Opened = 2;
		spin_unlock(g_pAF_SpinLock);
	}

	if (g_u4CurrPosition == a_u4Position)
		return 0;

	spin_lock(g_pAF_SpinLock);
	g_u4TargetPosition = a_u4Position;
	spin_unlock(g_pAF_SpinLock);

	if (setVCMPos(g_u4TargetPosition) == 0) {
		spin_lock(g_pAF_SpinLock);
		g_u4CurrPosition = (unsigned long)g_u4TargetPosition;
		spin_unlock(g_pAF_SpinLock);
	} else {
		LOG_INF("set I2C failed when moving the motor\n");
		return -EIO;
	}

	return 0;
}

static inline int setAFInf(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock);
	g_u4AF_INF = a_u4Position;
	spin_unlock(g_pAF_SpinLock);
	return 0;
}

static inline int setAFMacro(unsigned long a_u4Position)
{
	spin_lock(g_pAF_SpinLock);
	g_u4AF_MACRO = a_u4Position;
	spin_unlock(g_pAF_SpinLock);
	return 0;
}

static int AK7371AF_IMX230SY_AF_Init_Thread(void)
{
	unsigned long u4Max, u4Min, u4Mid;

	if (g_pstAF_I2Cclient == NULL)
		return -ENODEV;

	u4Max = g_u4AF_MACRO;
	if (u4Max > 0x3FF)
		u4Max = 0x3FF;

	u4Min = g_u4AF_INF;
	if (u4Min > 0x3FF)
		u4Min = 0x3FF;

	u4Mid = (u4Max + u4Min) >> 1;

	if (s4AF_WriteReg(0x02, 0x00) < 0)
		return -EIO;

	msleep(20);

	if (moveAF(u4Mid) < 0)
		return -EIO;

	g_u4AF_InitDone = 1;
	return 0;
}


/* ////////////////////////////////////////////////////////////// */
#ifndef mcuIOC_T_SETPARA
#define mcuIOC_T_SETPARA _IOW('L', 0, stMCU_PARA_stub)
typedef struct {
    unsigned int u4CmdId;
    unsigned int u4Param;
} stMCU_PARA_stub;
#endif

long AK7371AF_Ioctl(struct file *a_pstFile, unsigned int a_u4Command, unsigned long a_u4Param)
{
    long i4RetValue = 0;

    switch (a_u4Command) {
    case AFIOC_G_MOTORINFO:
        i4RetValue = getAFInfo((__user stAF_MotorInfo *)(a_u4Param));
        break;

    case AFIOC_T_MOVETO:
        i4RetValue = moveAF(a_u4Param);
        break;

    case AFIOC_T_SETINFPOS:
        i4RetValue = setAFInf(a_u4Param);
        break;

    case AFIOC_T_SETMACROPOS:
        i4RetValue = setAFMacro(a_u4Param);
        break;

    case AFIOC_G_MOTORCALPOS: {
        stAF_MotorCalPos stCalPos;
        stCalPos.u4MacroPos = g_u4AF_MACRO;
        stCalPos.u4InfPos = g_u4AF_INF;
        if (copy_to_user((__user stAF_MotorCalPos *)a_u4Param,
                         &stCalPos, sizeof(stAF_MotorCalPos)))
            i4RetValue = -EFAULT;
        break;
    }

    case AFIOC_S_SETPARA: {
        stAF_MotorCmd stCmd;
        if (copy_from_user(&stCmd, (__user stAF_MotorCmd *)a_u4Param,
                           sizeof(stAF_MotorCmd))) {
            i4RetValue = -EFAULT;
            break;
        }
        LOG_INF("AFIOC_S_SETPARA: cmdId=%u, param=%u\n",
                stCmd.u4CmdID, stCmd.u4Param);
        /* Заглушка: конкретная обработка зависит от cmdId */
        break;
    }

    case AFIOC_S_SETDRVNAME: {
        stAF_MotorName stName;
        memset(&stName, 0, sizeof(stName));
        strncpy((char *)stName.uMotorName, AF_DRVNAME,
                sizeof(stName.uMotorName) - 1);
        if (copy_to_user((__user stAF_MotorName *)a_u4Param,
                         &stName, sizeof(stAF_MotorName)))
            i4RetValue = -EFAULT;
        break;
    }

    case mcuIOC_T_SETPARA: {
        stMCU_PARA_stub stPara;
        if (copy_from_user(&stPara, (__user void *)a_u4Param,
                           sizeof(stPara))) {
            /* Некоторые HAL передают параметр по значению, а не по указателю.
             * Если copy_from_user падает — пробуем интерпретировать
             * a_u4Param как значение (cmdId в старших битах, param в младших
             * или наоборот). Для безопасности просто возвращаем 0.
             */
            LOG_INF("mcuIOC_T_SETPARA: param=0x%lx (by value)\n", a_u4Param);
            i4RetValue = 0;
            break;
        }
        LOG_INF("mcuIOC_T_SETPARA: cmdId=%u, param=%u\n",
                stPara.u4CmdId, stPara.u4Param);
        /* Заглушка: HAL шлёт cmdId=1, param=0.
         * Конкретная реакция (сброс VCM, инициализация) зависит от платформы.
         * Возвращаем 0, чтобы HAL продолжил инициализацию.
         */
        i4RetValue = 0;
        break;
    }

    default:
        LOG_INF("unsupported ioctl: 0x%x\n", a_u4Command);
        i4RetValue = -EPERM;
        break;
    }

    return i4RetValue;
}

/* Main jobs: */
/* 1.Deallocate anything that "open" allocated in private_data. */
/* 2.Shut down the device on last close. */
/* 3.Only called once on last time. */
/* Q1 : Try release multiple times. */
int AK7371AF_Release(struct inode *a_pstInode, struct file *a_pstFile)
{
	if (*g_pAF_Opened == 2) {
		s4AF_WriteReg(0x02, 0x20);
		msleep(20);
	}

	*g_pAF_Opened = 0;

	return 0;
}

static void af_init_work_handler(struct work_struct *work)
{
	AK7371AF_IMX230SY_AF_Init_Thread();
}

void AK7371AF_SetI2Cclient(struct i2c_client *pstAF_I2Cclient, spinlock_t *pAF_SpinLock, int *pAF_Opened)
{
	g_pstAF_I2Cclient = pstAF_I2Cclient;
	g_pAF_SpinLock = pAF_SpinLock;
	g_pAF_Opened = pAF_Opened;

	if (g_pstAF_I2Cclient && !g_u4AF_InitDone) {
		g_u4AF_InitDone = 1;
		INIT_WORK(&af_init_work, af_init_work_handler);
		schedule_work(&af_init_work);
	}
}

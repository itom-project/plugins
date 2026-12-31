#ifndef UHLREGISTER_H
#define UHLREGISTER_H

#include "common/addInInterface.h"

#include <qsharedpointer.h>
#include "dialogUhl.h"
#include "dockWidgetUhl.h"

#include <qmetatype.h>
#include <qelapsedtimer.h>
#include <atomic>

//----------------------------------------------------------------------------------------------------------------------------------
class UhlRegister : public ito::AddInActuator //, public DummyGrabberInterface
{
    Q_OBJECT

    protected:
        ~UhlRegister();
        UhlRegister();

        /*void connectNotify ( const char * signal );
        void disconnectNotify ( const char * signal );*/
        ito::RetVal waitForDone(const int timeoutMS = -1, const QVector<int> axis = QVector<int>() /*if empty -> all axis*/, const int flags = 0 /*for your use*/);

    public:
        friend class UhlRegisterInterface;
        const ito::RetVal showConfDialog(void);
        int hasConfDialog(void) { return 1; }; //!< indicates that this plugin has got a configuration dialog

        // Jog (move as long as a button is pressed). These three methods are thread-safe and are directly called
        // by the toolbox, since the thread of the plugin is busy during the movement.
        int jogRequest(void); //!< a jog button has been pressed, returns the ID that has to be passed to the slot jog
        void jogKeepAlive(const int id); //!< has to be called repeatedly while the button is pressed, else the axis stops
        void jogRelease(void); //!< the button has been released, the axis stops

    private:
        unsigned char m_spitchx ; // spindle pitch X in 100nm
//        m_spitchy     =   22,
//        m_spitchz     =   23,
        unsigned char m_resolution; // step per digit of traverse path
        ito::AddInDataIO *m_pSer;
        int m_numAxis;
        double m_scale; // in steps per m
        long m_stepperspeed;
        int m_accel;  // RAMP
        int m_async;
        int m_inverse[3];
        int m_joyEnabled;
        int m_posrequestlisteners;

        QElapsedTimer m_jogClock;
        std::atomic<int> m_jogCounter; // ID of the latest jog request
        std::atomic<int> m_jogHeld; // ID of the jog request whose button is pressed, 0: none
        std::atomic<qint64> m_jogAlive; // time of the last sign of life of the toolbox in ms (m_jogClock)

        bool jogWanted(const int id) const;
        const ito::RetVal jogMove(const int axis, const int direction, const double speed, const int id);
        const ito::RetVal jogStop(const int axis);

//        char namesAxis[3][2]; // axis name as string
//        double offset; // Coordinate of origin in steps
//        int axis;
//        int version;
//        int usecount;
//        int opencnt;
//        unsigned char activeAxis; // Active axis [0..n-1]
//        unsigned short locked;
        const ito::RetVal UhlSetPos(QVector<int> axis, QVector<double> pos, const unsigned char absrelflag, ItomSharedSemaphore *waitCond);
        const ito::RetVal AnalyseAnswer(char *bufData);
        const ito::RetVal UhlAxisSync(void);
        const ito::RetVal DummyRead(void);
        const ito::RetVal UhlReadString(char buf[], const int bufsize);
        const ito::RetVal UhlReadRegL(const unsigned char reg, long *plval);
        const ito::RetVal UhlWriteReg(const unsigned char reg);
        const ito::RetVal UhlWriteRegB(const unsigned char reg, const unsigned char ch);
        const ito::RetVal UhlWriteRegL(const unsigned char reg, const long lval);
        const ito::RetVal UhlStatus(void);
        const ito::RetVal UhlJoystickOn(void);
        const ito::RetVal UhlJoystickOff(void);
//        const ito::RetVal UhlWaitForAnswer(const int timeout,  QVector<int> axis);
        const ito::RetVal UhlCheckAxisNumber(const int axis);
        const ito::RetVal UhlCheckAxisNumber(QVector<int> axis);

        static void doNotDelSharedPtr(char * /*ptr*/) {}; //workaround for deleter for QSharedPointer, such that the pointer is NOT deleted if shared-pointer's reference drops towards zero.

    signals:
        //! a jog movement has ended. message is empty if it has been stopped by releasing the button
        void jogFinished(int id, QString message);

        //void parametersChanged(QMap<QString, ito::Param> params);
//        void PositioningStatusChanged(bool Running);
//        void SentStatusChanged(int Status);
//        void SentPositionChanged(QVector<int> axis,QVector<double> pos);

    public slots:

        ito::RetVal getParam(QSharedPointer<ito::Param> val, ItomSharedSemaphore *waitCond = NULL);    //* returns parameter of m_params with key name.*/
        ito::RetVal setParam(QSharedPointer<ito::ParamBase> val, ItomSharedSemaphore *waitCond = NULL);    //* sets parameter of m_params with key name.*/

        ito::RetVal init(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, ItomSharedSemaphore *waitCond = NULL);
        ito::RetVal close(ItomSharedSemaphore *waitCond);

        //! Starts calibration for a single axis
        ito::RetVal calib(const int axis, ItomSharedSemaphore *waitCond = NULL);
        //! Starts calibration for all axis -> calls single axis version
        ito::RetVal calib(const QVector<int> axis, ItomSharedSemaphore *waitCond = NULL);
        //! Not implelemted yet
        ito::RetVal setOrigin(const int axis, ItomSharedSemaphore *waitCond = NULL);
        //! Not implelemted yet
        ito::RetVal setOrigin(const QVector<int> axis, ItomSharedSemaphore *waitCond = NULL);
        //! Reads out status request answer and gives back ito::retOk or ito::retError
        ito::RetVal getStatus(QSharedPointer<QVector<int> > status, ItomSharedSemaphore *waitCond);
        //! Get the position of a single axis
        ito::RetVal getPos(const int axis, QSharedPointer<double> pos, ItomSharedSemaphore *waitCond);
        //! Get the position of a all axis -> calls single axis version
        ito::RetVal getPos(const QVector<int> axis, QSharedPointer<QVector<double> > pos, ItomSharedSemaphore *waitCond);
        //! Set an absolute position and go there. Waits if m_async=0. Calls PISetPos of axis=0 else ito::retError
        ito::RetVal setPosAbs(const int axis, const double pos, ItomSharedSemaphore *waitCond = NULL);
        //! Set an absolute position and go there. Waits if m_async=0. Calls PISetPos of axis[0]=0 && axis.size()=1 else ito::retError
        ito::RetVal setPosAbs(const QVector<int> axis, QVector<double> pos, ItomSharedSemaphore *waitCond = NULL);
        //! Set a relative offset of current position and go there. Waits if m_async=0. Calls PISetPos of axis=0 else ito::retError
        ito::RetVal setPosRel(const int axis, const double pos, ItomSharedSemaphore *waitCond = NULL);
        //! Set a relative offset of current position and go there. Waits if m_async=0. Calls PISetPos of axis[0]=0 && axis.size()=1 else ito::retError
        ito::RetVal setPosRel(const QVector<int> axis, QVector<double> pos, ItomSharedSemaphore *waitCond = NULL);

        //! Emits status and position if triggered. Used form the dockingwidget
        ito::RetVal requestStatusAndPosition(bool sendCurrentPos, bool sendTargetPos);

        //! Moves one axis with the given speed in mm/s as long as the jog request id is held
        void jog(int axis, int direction, double speed, int id);

    private slots:
        void dockWidgetVisibilityChanged(bool visible); //overwritten from AddInBase
};

//----------------------------------------------------------------------------------------------------------------------------------
class UhlRegisterInterface : public ito::AddInInterfaceBase
{
    Q_OBJECT
    Q_PLUGIN_METADATA(IID "ito.AddInInterfaceBase" )
    Q_INTERFACES(ito::AddInInterfaceBase)
    PLUGIN_ITOM_API

    protected:

    public:
        UhlRegisterInterface();
        ~UhlRegisterInterface();
        ito::RetVal getAddInInst(ito::AddInBase **addInInst);

    private:
        ito::RetVal closeThisInst(ito::AddInBase **addInInst);


    signals:

    public slots:
};

//----------------------------------------------------------------------------------------------------------------------------------

#endif // SERIALIO_H

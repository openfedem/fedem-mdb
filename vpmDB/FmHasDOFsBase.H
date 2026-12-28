// SPDX-FileCopyrightText: 2023 SAP SE
//
// SPDX-License-Identifier: Apache-2.0
//
// This file is part of FEDEM - https://openfedem.org
////////////////////////////////////////////////////////////////////////////////

/*!
  \file FmHasDOFsBase.H
  \brief Base class for model data objects with degrees of freedom (DOFs).
*/

#ifndef FM_HAS_DOFS_BASE_H
#define FM_HAS_DOFS_BASE_H

#include "vpmDB/FmIsPositionedBase.H"
#include "vpmDB/FmDofLoad.H"
#include "vpmDB/FmDofMotion.H"


/*!
  \brief Base class for model data objects with degrees of freedom (DOFs).
  \details This class has additional data fields which are common for all the
  objects which are associated with degrees of fredom in the FE assembly model,
  such as Triads and Joints. This is typically data for loads and motions
  connected to individual DOFs, as well as initial conditions.
*/

class FmHasDOFsBase : public FmIsPositionedBase
{
  //! \cond DO_NOT_DOCUMENT
  Fmd_DB_HEADER_INIT();
  //! \endcond

public:
  //! \brief Assigns \a load to the specified \a dof.
  bool setLoadAtDOF  (int dof, FmDofLoad* load, bool forceReplace = false);
  //! \brief Assigns prescribed motion \a pm to the specified \a dof.
  bool setMotionAtDOF(int dof, FmDofMotion* pm, bool forceReplace = false);

  //! \brief Returns the load at the given \a dof, if any.
  FmDofLoad* getLoadAtDOF(int dof, bool createIfNone = false);
  //! \brief Returns the prescribed motion at the given \a dof, if any.
  virtual FmDofMotion* getMotionAtDOF(int dof, bool createIfNone = false);

  //! \brief Returns the base ID for the load at the given \a dof, if any.
  int getLoadBaseID  (int dof) const;
  //! \brief Returns the base ID for the motion at the given \a dof, if any.
  int getMotionBaseID(int dof) const;

  //! \brief Removes the load at the given \a dof.
  void releaseLoadAtDOF  (int dof);
  //! \brief Removes the motion at the given \a dof.
  void releaseMotionAtDOF(int dof);

  //! \brief Returns the DOF index for the given \a load.
  int atWhatDOF(const FmDofLoad* load) const;
  //! \brief Returns the DOF index for the given motions \a pm.
  int atWhatDOF(const FmDofMotion* pm) const;

  // From FmSimulationModelBase
  void initAfterResolve() override;

  //! \brief Enumerator for DOF-management.
  enum DOFType {
    X_TRANS = 0,
    Y_TRANS = 1,
    Z_TRANS = 2,
    X_ROT   = 3,
    Y_ROT   = 4,
    Z_ROT   = 5,
    MAX_DOF = 6
  };

  //! \brief Enumerator for various DOF-statuses.
  enum DOFStatus {
    FREE,
    FIXED,
    PRESCRIBED,
    FREE_DYNAMICS,
    SPRING_CONSTRAINED,
    SPRING_DYNAMICS
  };

  FFaEnumMapping(DOFStatus) {
    FFaEnumEntry( FREE,               "FREE");
    FFaEnumEntry( FIXED,              "FIXED");
    FFaEnumEntry( PRESCRIBED,         "PRESCRIBED");
    FFaEnumEntry( FREE_DYNAMICS,      "FREE_DYNAMICS");
    FFaEnumEntry( SPRING_CONSTRAINED, "SPRING_CONSTRAINED");
    FFaEnumEntry( SPRING_DYNAMICS,    "SPRING_CONSTR_DYN");
    FFaEnumEntryEnd;
  };

  //! Convenience type alias
  using DOFStatusVec = std::vector<DOFStatusEnum>;

protected:
  //! \brief Output stream operator for vectors of DOF status values.
  friend std::ostream& operator<<(std::ostream& s, const DOFStatusVec& ds);
  //! \brief Input stream operator for vectors of DOF status values.
  friend std::istream& operator>>(std::istream& s, DOFStatusVec& ds);

public:
  //! \brief Returns an array of valid DOFs for this object.
  void getDOFs(IntVec& dofs) const;

  //! \brief Sets the status for all DOFs to either FIXED or FREE.
  bool setStatusForAllDOFs(bool fixed);
  //! \brief Sets the status for the specified \a dof.
  bool setStatusForDOF(int dof, int status);
  //! \brief Returns the boundary condition code for the specified \a dof.
  int getStatusCode(int dof) const;

  //! \brief Sets the status for the specified \a dof.
  virtual bool setStatusForDOF(int dof, DOFStatus status) = 0;
  //! \brief Returns the status for the specified \a dof.
  virtual DOFStatus getStatusOfDOF(int dof) const = 0;
  //! \brief Returns \e true if \a dof is a valid DOF in this object.
  virtual bool isLegalDOF(int dof) const = 0;
  //! \brief Returns \e true if this object has any constrained DOFs.
  virtual bool hasConstraints(bool fixedOnly = false) const = 0;
  //! \brief Returns \e true if all DOFs in this object are suppressed.
  virtual bool isSuppressed() const = 0;

  //! \brief Assigns initial velocity to the specified \a dof.
  virtual void setInitVel(int dof, double vel) = 0;
  //! \brief Returns the assigned initial velocity for the specified \a dof.
  double getInitVel(int dof, bool includeFixed = false) const;
  //! \brief Returns the assigned initial acceleration for the specified \a dof.
  double getInitAcc(int dof, bool includeFixed = false) const;

  // From FmIsRenderedBase
  void updateChildrenDisplayTopology() override;

protected:
  //! \brief Default constructor.
  FmHasDOFsBase();
  //! \brief The destructor deletes the associated loads and prescribed motions.
  virtual ~FmHasDOFsBase();

  //! \brief Initializes the load and prescribed motion fields for DOF \a i.
  //! \return The DOF name if \a i is an existing DOF, otherwise NULL.
  const char* completeInitDOF(int i);

  // From FmBase
  virtual bool cloneLocal(FmBase* obj, int depth);

  //! List of references to DOF load objects.
  FFaReference<FmDofLoad>   myLoads[MAX_DOF];
  //! List of references to prescribed motions objects.
  FFaReference<FmDofMotion> myMotions[MAX_DOF];

  //! Data field from the #myLoads member.
  FFaField<FFaReferenceBase*> myLoadFields[MAX_DOF];
  //! Data field from the #myMotions member.
  FFaField<FFaReferenceBase*> myMotionFields[MAX_DOF];

  FFaField<DoubleVec> initVel; //!< Initial velocities for each DOF
  FFaField<DoubleVec> initAcc; //!< Initial acceerations for each DOF
};


template<> inline
bool FFaField<FmHasDOFsBase::DOFStatusVec>::isPrintable() const
{
  return !myData.empty();
}

#endif

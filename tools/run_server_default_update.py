#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

#
# Moves an EC2 instance's persistent EBS data volumes to a new instance launched from a newer AMI. This script only
# handles instances whose ~/.spconfig declares SERVER_TYPE "default" (see spear.server.get_remote_spconfig(...)). Run
# run_server_default_pre_update.py first, because this script reads the files that it saves to
# --local-output-dir/<aws-instance-name> (including the update ID), and it doesn't recompute them. These files also
# include its other args (e.g., --aws-ami-id, --aws-region, and --ssh-key), so you only need to specify
# --aws-instance-name (and --local-output-dir, if you specified it for run_server_default_pre_update.py).
#
# Steps:
#
#     1.  Check the saved files (including the server type in the saved ~/.spconfig), the old instance, and where each
#         data volume is currently attached. If the new instance has already been renamed to <aws-instance-name>, the
#         update is already finished, so there is nothing to do. If the old instance has been stopped and started
#         again since the files were saved, they might be out of date, so we stop, and you need to run
#         run_server_default_pre_update.py again.
#     2.  Rename the previous <aws-instance-name>-old instance (if there is one) to <aws-instance-name>-terminated and
#         terminate it, and then rename the old instance to <aws-instance-name>-old and stop it. We process the
#         existing instances from oldest to newest, so it is easy to follow what is happening in the EC2 console.
#     3.  Launch a new instance named <aws-instance-name>-new from the new AMI with the old instance's subnet, key pair,
#         and security groups, wait for its first boot to finish, and stop it.
#     4.  Update the new instance to match the old instance: instance type, EBS optimization, metadata options, IAM
#         instance profile, tags, and the size, type, IOPS, and throughput of each volume provided by the AMI. We set
#         DeleteOnTermination on each volume provided by the AMI, because by convention, everything important lives
#         on data volumes.
#     5.  Snapshot each data volume, detach the data volumes from the old instance, attach them to the new instance
#         with the same device names, and start the new instance.
#     6.  Move the elastic IP (if the old instance has one) to the new instance.
#     7.  Over SSH, restore the /etc/fstab entries for the data volumes, the firewall rules in /etc/iptables, and
#         ~/.spconfig and its symlinks, and grow the filesystems on the volumes provided by the AMI.
#     8.  Set DeleteOnTermination on the old instance's remaining volumes, delete the snapshots that were taken during
#         previous updates, restore the old instance's termination and stop protection on the new instance, and
#         finally, rename the new instance to <aws-instance-name>, which marks the update as finished.
#
# So after each update, we keep exactly one previous instance (stopped, without its data volumes), along with the
# snapshots of the data volumes that were taken when it was replaced. Everything older is deleted.
#
# Every step checks the current state in AWS (and on the new instance) before changing anything, so if this script fails
# or is interrupted, it is safe to fix the problem and run it again with the same arguments, and it continues where it
# left off. Once the update is finished, running this script again reports that there is nothing to do, so to start
# another update, run run_server_default_pre_update.py again, which saves a new update ID. We find this update's
# new instance and snapshots by its update ID, so they can't be confused with those of a different update. We don't
# prompt for confirmation, and we stop at the first failed check.
#
# If the old instance doesn't have an elastic IP, its public IP address is lost when it is stopped, and the new
# instance gets a different one.
#
# Requires the system ssh client. See run_server_default_pre_update.py for how AWS credentials are read.
#
# Example:
#
#     python run_server_default_update.py \
#         --aws-instance-name my-aws-instance
#

import argparse
import os
import spear


parser = argparse.ArgumentParser()
parser.add_argument("--aws-instance-name", required=True) # value of the old instance's Name tag before the update
parser.add_argument("--local-output-dir", default=spear.path.realpath(os.path.dirname(__file__), "tmp", "run_server")) # same as for run_server_default_pre_update.py
args = parser.parse_args()

server_type = "default"


if __name__ == "__main__":

    # local

    saved = spear.server.read_local_output_files(args=args, server_type=server_type)
    spear.server.check_local_ssh(args=args)

    # aws

    aws_session = spear.server.create_aws_session(aws_region=args.aws_region, aws_profile=args.aws_profile)
    spear.server.check_aws_caller_identity(aws_session=aws_session)
    old_instance = spear.server.get_aws_old_instance(aws_session=aws_session, saved=saved)
    new_instance = spear.server.get_aws_new_instance(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance)

    if new_instance is not None and spear.server.get_aws_tag(resource=new_instance, key="Name") == args.aws_instance_name:

        spear.log(
            f"The new instance {new_instance['InstanceId']} is already named '{args.aws_instance_name}', so this update is already finished, ",
            "and there is nothing to do. To start another update, run run_server_default_pre_update.py again.")

    else:

        spear.server.check_aws_old_instance(args=args, saved=saved, old_instance=old_instance)
        spear.server.retire_aws_old_instances(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance)
        new_instance = spear.server.update_aws_new_instance(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance, new_instance=new_instance)
        new_instance = spear.server.move_aws_data_volumes(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance, new_instance=new_instance)
        args.ssh_host = new_instance["PublicIpAddress"]
        remote_volumes = spear.server.update_remote_new_instance(args=args, saved=saved, new_instance=new_instance, server_type=server_type)
        spear.server.finish_aws_server_update(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance, new_instance=new_instance)
        spear.server.log_aws_new_instance(args=args, aws_session=aws_session, saved=saved, new_instance_id=new_instance["InstanceId"], remote_volumes=remote_volumes)

        old_instance_name = spear.server.get_aws_old_instance_name(aws_instance_name=args.aws_instance_name)
        snapshot_description = spear.server.get_aws_snapshot_description(args=args, old_instance_id=old_instance["InstanceId"], update_id=saved["update_id"])
        spear.log(
            f"The old instance {old_instance['InstanceId']} is now named '{old_instance_name}'. ",
            "It is stopped, and it will be terminated (along with its remaining volumes) by the next update. ",
            f"The snapshots with the description '{snapshot_description}' will also be deleted by the next update. ",
            "To start the next update, run run_server_default_pre_update.py again.")

    spear.log("Done.")
